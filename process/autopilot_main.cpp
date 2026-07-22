/**
 * autopilot_main.cpp — Autopilote (Autopilot Node)
 *
 * Architecture multirotor :
 *   - THRUST controle l'altitude (InnerLoop : err_alt + amortissement vy)
 *   - PITCH  controle la vitesse horizontale (OuterLoop : err_vx -> pitch)
 *
 * Compilation Windows :
 *   g++ -std=c++17 -Wall -O2
 *       -I src/physics -I src/sensors -I src/estimation
 *       -I src/control -I src/guidance
 *       -I src/core -I src/utils -I src/mission -I src/network
 *       -I process
 *       process/autopilot_main.cpp src/physics/DynamicsModel.cpp
 *       -o autopilot.exe -lws2_32
 */

#include "sil_network.hpp"
#include "DynamicsModel.hpp"
#include "ExtendedKalmanFilter.hpp"
#include "OuterLoop.hpp"
#include "InnerLoop.hpp"
#include "PurePursuit.hpp"
#include "WaypointManager.hpp"
#include "ConfigLoader.hpp"
#include "Logger.hpp"

#include <iostream>
#include <iomanip>
#include <chrono>
#include <thread>
#include <atomic>
#include <csignal>

using namespace sil;

static std::atomic<bool> running{true};
static void onSignal(int) { running = false; }

int main() {
    std::signal(SIGINT, onSignal);
    sil_net_init();

    std::cout << "=== Autopilot Node ===\n"
              << "  Ecoute   : UDP :" << core::PORT_AUTOPILOT << "\n"
              << "  -> Plant : UDP :" << core::PORT_PLANT << "\n"
              << "  -> GCS   : UDP :" << core::PORT_MONITOR << "\n\n";

    // ── EKF ───────────────────────────────────────────────────────────────
    estimation::ExtendedKalmanFilter ekf;

    // ── Guidage ───────────────────────────────────────────────────────────
    guidance::WaypointManager wp_mgr;
    wp_mgr.setWaypoints({
        {100.0, 15.0, 0}, {200.0, 22.0, 1},
        {350.0, 25.0, 2}, {500.0, 18.0, 3}, {630.0, 8.0, 4},
    });
    guidance::PurePursuit pursuit(
        guidance::PurePursuitConfig{18.0, 10.0, 8.0, 4.0, 30.0});

    // ── PID cascade multirotor ────────────────────────────────────────────
    // OuterLoop : erreur vitesse horizontale -> pitch desire
    control::OuterLoopConfig outer_cfg;
    outer_cfg.vx_pid = control::PIDConfig{
        0.02,    // kp : err=5m/s -> pitch=0.1 rad
        0.002,   // ki
        0.01,    // kd
        -0.15,   // out_min
         0.15,   // out_max
        -0.08,   // int_min
         0.08    // int_max
    };
    outer_cfg.vx_setpoint   = 8.0;
    outer_cfg.max_pitch_cmd = 0.15;

    // InnerLoop : pitch desire -> elevator + thrust (altitude)
    control::InnerLoopConfig inner_cfg;
    inner_cfg.pitch_pid = control::PIDConfig{
        0.3,    // kp
        0.01,   // ki
        0.05,   // kd
        -0.15,  // out_min (elevator)
         0.15,  // out_max
        -0.08,  // int_min
         0.08   // int_max
    };
    inner_cfg.thrust_base   = 19.62;   // m*g
    inner_cfg.thrust_kp_alt =  0.8;    // N/m
    inner_cfg.thrust_min    =  0.0;
    inner_cfg.thrust_max    = 28.0;

    control::OuterLoop outer(outer_cfg);
    control::InnerLoop inner(inner_cfg);

    // ── Logger ────────────────────────────────────────────────────────────
    utils::Logger log("autopilot_log.csv",
        {"x_est","y_est","vx_est","pitch_cmd","thrust","elevator"});

    // ── Sockets ───────────────────────────────────────────────────────────
    SilSocket sock = sil_make_socket();
    sil_bind(sock, core::PORT_AUTOPILOT);
    const sockaddr_in plant_addr = sil_make_addr("127.0.0.1", core::PORT_PLANT);
    const sockaddr_in gcs_addr   = sil_make_addr("127.0.0.1", core::PORT_MONITOR);

    constexpr double DT = 0.01;
    uint32_t seq = 0;
    double   t   = 0.0;

    sensors::GpsMeasurement       gm;
    sensors::ImuMeasurement       im;
    sensors::AltimeterMeasurement am;
    im.valid = true; am.valid = true;
    im.ay = 9.81;

    std::cout << "Autopilote actif. En attente de donnees plant...\n\n";

    while (running) {
        const auto t0 = std::chrono::steady_clock::now();

        // 1. Recevoir STATE_FRAME
        core::SilFrame rx;
        if (sil_recv_frame(sock, rx) > 0 &&
            rx.msg_type == core::MsgType::STATE_FRAME) {

            gm.x = rx.payload[0]; gm.y = rx.payload[1];
            gm.valid = rx.payload[7] > 0.5f;
            im.omega = rx.payload[5]; im.valid = true;
            am.altitude = rx.payload[6]; am.valid = true;

            // 2. EKF
            const auto& est = ekf.update(
                estimation::SensorBundle{gm, im, am}, DT);

            // 2b. Attitude AHRS : le pitch vient de la mesure directe
            //     (payload[4] du plant = attitude AHRS, comme sur un vrai drone)
            estimation::EstimatedState est_ctrl = est;
            est_ctrl.pitch = rx.payload[4];

            // 3. Guidage
            const auto go = pursuit.update(est_ctrl, wp_mgr.getWaypoints(), DT);

            // 4. PID cascade multirotor
            //    - vitesse horizontale du guidage -> OuterLoop -> pitch
            //    - altitude du guidage -> InnerLoop (thrust)
            if (go.mission_complete) {
                outer.setVxSetpoint(0.0);
            } else {
                outer.setVxSetpoint(go.vx_setpoint);
            }
            const double err_alt   = go.altitude_setpoint - est_ctrl    .y;
            const double pitch_cmd = outer.update(est_ctrl, DT);
            const auto   cmd       = inner.update(pitch_cmd, est_ctrl, err_alt, DT);

            // 5. THRUST_CMD -> plant
            core::SilFrame tx;
            tx.msg_type    = core::MsgType::THRUST_CMD;
            tx.sequence_id = seq;
            tx.process_id  = core::PID_AUTOPILOT;
            tx.timestamp_us= static_cast<int64_t>(t * 1e6);
            tx.payload[0]  = static_cast<float>(cmd.thrust);
            tx.payload[1]  = static_cast<float>(cmd.elevator);
            sil_send_frame(sock, tx, plant_addr);

            // 6. STATE_FRAME EKF -> GCS
            core::SilFrame ef;
            ef.msg_type    = core::MsgType::STATE_FRAME;
            ef.sequence_id = seq;
            ef.process_id  = core::PID_AUTOPILOT;
            ef.timestamp_us= static_cast<int64_t>(t * 1e6);
            ef.payload[0]  = static_cast<float>(est.x);
            ef.payload[1]  = static_cast<float>(est.y);
            ef.payload[2]  = static_cast<float>(est.vx);
            ef.payload[3]  = static_cast<float>(est.vy);
            ef.payload[4]  = static_cast<float>(rx.payload[4] * 180.0 / SIL_PI);
            ef.payload[5]  = static_cast<float>(go.current_wp_index);
            ef.payload[6]  = static_cast<float>(est.bias_ax);
            ef.payload[7]  = static_cast<float>(ekf.getCovDiag(1));
            sil_send_frame(sock, ef, gcs_addr);

            log.write({est.x, est.y, est.vx, pitch_cmd,
                       cmd.thrust, cmd.elevator});

            if (seq % 100 == 0) {
                std::cout << std::fixed
                    << "t=" << std::setprecision(1) << t
                    << "s  y_est=" << std::setprecision(2) << est.y
                    << "m  sp_alt=" << go.altitude_setpoint
                    << "  sp_vx=" << go.vx_setpoint
                    << "  T=" << std::setprecision(1) << cmd.thrust
                    << "N  WP" << go.current_wp_index << "\n";
            }

            ++seq; t += DT;
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        const auto elapsed = std::chrono::steady_clock::now() - t0;
        const auto sleep_time = std::chrono::milliseconds(10) - elapsed;
        if (sleep_time > std::chrono::milliseconds(0))
            std::this_thread::sleep_for(sleep_time);
    }

    sil_close(sock);
    sil_net_cleanup();
    std::cout << "\nAutopilote arrete.\n";
    return 0;
}