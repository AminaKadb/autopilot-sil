/**
 * autopilot_main.cpp — Autopilote (Autopilot Node)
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
#include "../src/physics/DynamicsModel.hpp"
#include "../src/estimation/ExtendedKalmanFilter.hpp"
#include "../src/control/OuterLoop.hpp"
#include "../src/control/InnerLoop.hpp"
#include "../src/guidance/PurePursuit.hpp"
#include "../src/guidance/WaypointManager.hpp"
#include "../src/core/ConfigLoader.hpp"
#include "../src/utils/Logger.hpp"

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
        guidance::PurePursuitConfig{18.0, 10.0, 11.0, 6.0, 30.0});

    // ── PID cascade multirotor ────────────────────────────────────────────
    // OuterLoop : erreur altitude -> pitch desire
    // Multirotor : pitch petit suffit, gains moderes
    control::OuterLoopConfig outer_cfg;
    outer_cfg.alt_pid = control::PIDConfig{
        0.008,   // kp : err=20m -> pitch=0.16 rad
        0.001,   // ki
        0.005,   // kd
        -0.30,   // out_min
         0.30,   // out_max
        -0.15,   // int_min
         0.15    // int_max
    };
    outer_cfg.altitude_setpoint = 20.0;

    // InnerLoop : pitch desire -> elevator + thrust
    // Multirotor : elevator agit directement sur omega
    control::InnerLoopConfig inner_cfg;
    inner_cfg.pitch_pid = control::PIDConfig{
        0.8,    // kp
        0.05,   // ki
        0.1,    // kd
        -0.25,  // out_min (elevator)
         0.25,  // out_max
        -0.15,  // int_min
         0.15   // int_max
    };
    inner_cfg.thrust_base   = 19.62;   // m*g
    inner_cfg.thrust_kp_alt =  0.5;    // N/m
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

            // 3. Guidage
            const auto go = pursuit.update(est, wp_mgr.getWaypoints(), DT);

            // 4. PID
            outer.setAltitudeSetpoint(go.altitude_setpoint);
            const double err_alt   = go.altitude_setpoint - est.y;
            const double pitch_cmd = outer.update(est, DT);
            const auto   cmd       = inner.update(pitch_cmd, est, err_alt, DT);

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
            ef.payload[4]  = static_cast<float>(est.pitch);
            ef.payload[5]  = static_cast<float>(im.omega);
            ef.payload[6]  = static_cast<float>(est.bias_ax);
            ef.payload[7]  = static_cast<float>(ekf.getCovDiag(1));
            sil_send_frame(sock, ef, gcs_addr);

            log.write({est.x, est.y, est.vx, pitch_cmd,
                       cmd.thrust, cmd.elevator});

            if (seq % 100 == 0) {
                std::cout << std::fixed
                    << "t=" << std::setprecision(1) << t
                    << "s  y_est=" << std::setprecision(2) << est.y
                    << "m  sp=" << go.altitude_setpoint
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
