/**
 * plant_main.cpp — Simulateur de vol (Plant Node)
 *
 * Compilation Windows (depuis la racine) :
 *   g++ -std=c++17 -Wall -O2
 *       -I src/physics -I src/sensors -I src/estimation
 *       -I src/control -I src/guidance
 *       -I src/core -I src/utils -I src/mission -I src/network
 *       -I process
 *       process/plant_main.cpp src/physics/DynamicsModel.cpp
 *       -o plant.exe -lws2_32
 *
 * Compilation Linux (tests) :
 *   g++ -std=c++17 -Wall -O2 [memes flags sans -lws2_32] -lm
 */

#include "sil_network.hpp"
#include "../src/physics/DynamicsModel.hpp"
#include "../src/physics/EulerIntegrator.hpp"
#include "../src/physics/EnvironmentModel.hpp"
#include "../src/sensors/GpsSensor.hpp"
#include "../src/sensors/ImuSensor.hpp"
#include "../src/sensors/Altimeter.hpp"
#include "../src/core/ConfigLoader.hpp"
#include "../src/utils/Logger.hpp"
#include "../src/mission/MissionExecutor.hpp"

#include <iostream>
#include <iomanip>
#include <chrono>
#include <thread>
#include <atomic>
#include <csignal>
#include <cmath>

using namespace sil;

static std::atomic<bool> running{true};
static void onSignal(int) { running = false; }

int main() {
    std::signal(SIGINT, onSignal);
    sil_net_init();

    std::cout << "=== Plant Node ===\n"
              << "  Ecoute        : UDP :" << core::PORT_PLANT << "\n"
              << "  -> Autopilote : UDP :" << core::PORT_AUTOPILOT << "\n"
              << "  -> GCS        : UDP :" << core::PORT_MONITOR << "\n\n";

    // ── Config ────────────────────────────────────────────────────────────
    core::ConfigLoader ac_cfg("config/aircraft.json");
    core::ConfigLoader env_file("config/environment.json");

    physics::AircraftConfig ac;
    ac.mass        = ac_cfg.getDouble("mass",        2.0);
    ac.inertia     = ac_cfg.getDouble("inertia",     0.05);
    ac.wing_area   = ac_cfg.getDouble("wing_area",   0.25);
    ac.cd          = ac_cfg.getDouble("cd",           0.04);
    ac.cl_alpha    = ac_cfg.getDouble("cl_alpha",    3.5);
    ac.cm_elevator = ac_cfg.getDouble("cm_elevator", 1.2);
    ac.gravity     = ac_cfg.getDouble("gravity",     9.81);
    ac.rho         = ac_cfg.getDouble("rho",         1.225);

    physics::EnvironmentConfig ec;
    ec.wind_vx         = env_file.getDouble("wind_vx",         0.0);
    ec.gust_magnitude  = env_file.getDouble("gust_magnitude",  3.0);
    ec.gust_period_s   = env_file.getDouble("gust_period_s",  15.0);
    ec.gust_duration_s = env_file.getDouble("gust_duration_s", 2.0);
    ec.turbulence_std  = env_file.getDouble("turbulence_std",  0.1);

    // ── Physique ──────────────────────────────────────────────────────────
    physics::DynamicsModel    drone(ac, std::make_unique<physics::EulerIntegrator>());
    physics::EnvironmentModel env(ec);
    drone.setState(physics::State{});

    // ── Capteurs ──────────────────────────────────────────────────────────
    sensors::GpsSensor gps(drone, sensors::GpsConfig{10.0, 2.0, 1.5});
    sensors::ImuSensor imu(drone, sensors::ImuConfig{100.0, 0.3, 0.01, 0.002, 0.5});
    sensors::Altimeter alt(drone, sensors::AltimeterConfig{50.0, 0.3, 0.05, 3});

    // ── Logger ────────────────────────────────────────────────────────────
    utils::Logger log("plant_log.csv",
        {"x","y","vx","vy","pitch_deg","thrust","elevator","wind_vx"});

    // ── Sockets ───────────────────────────────────────────────────────────
    SilSocket sock = sil_make_socket();
    sil_bind(sock, core::PORT_PLANT);

    const sockaddr_in ap_addr  = sil_make_addr("127.0.0.1", core::PORT_AUTOPILOT);
    const sockaddr_in gcs_addr = sil_make_addr("127.0.0.1", core::PORT_MONITOR);

    // ── Boucle 100 Hz ────────────────────────────────────────────────────
    constexpr double DT = 0.01;
    uint32_t seq = 0;
    double   t   = 0.0;
    physics::Command cmd{20.0, 0.0};

    std::cout << "Simulation demarree. Ctrl+C pour arreter.\n\n";

    while (running) {
        const auto t0 = std::chrono::steady_clock::now();

        // 1. Recevoir THRUST_CMD
        core::SilFrame rx;
        if (sil_recv_frame(sock, rx) > 0 &&
            rx.msg_type == core::MsgType::THRUST_CMD) {
            cmd.thrust   = rx.payload[0];
            cmd.elevator = rx.payload[1];
        }

        // 2. Decollage open-loop (3 phases)
        const auto& st = drone.getState();
        if (st.y < 15.0) {
            // Phase A : acceleration horizontale
            if (st.vx < 12.0 && st.y < 0.5) {
                cmd.thrust = 28.0; cmd.elevator = 0.0;
            }
            // Phase B : rotation nose-up
            else if (st.pitch < 0.262 && st.y < 1.0) {
                cmd.thrust = 28.0; cmd.elevator = 0.022;
            }
            // Phase C : montee
            else {
                cmd.thrust = 28.0;
                cmd.elevator = std::clamp(-st.pitch * 0.02, -0.01, 0.01);
            }
        }
        // Phase D : altitude atteinte -> PID autopilote prend le relais
        // (cmd recue de l'autopilote via UDP)

        // 3. Physique
        env.update(DT);
        gps.update(DT); imu.update(DT); alt.update(DT);
        drone.step(cmd, env, DT);

        const auto& s  = drone.getState();
        const auto& ac2= drone.getActuator();
        const auto  w  = env.getWind();
        const auto& gm = gps.getMeasurement();
        const auto& im = imu.getMeasurement();
        const auto& am = alt.getMeasurement();

        // 4. STATE_FRAME -> autopilote
        {
            core::SilFrame f;
            f.msg_type    = core::MsgType::STATE_FRAME;
            f.sequence_id = seq;
            f.process_id  = core::PID_PLANT;
            f.timestamp_us= static_cast<int64_t>(t * 1e6);
            f.payload[0]  = gm.valid ? static_cast<float>(gm.x) : static_cast<float>(s.x);
            f.payload[1]  = gm.valid ? static_cast<float>(gm.y) : static_cast<float>(s.y);
            f.payload[2]  = static_cast<float>(s.vx);
            f.payload[3]  = static_cast<float>(s.vy);
            f.payload[4]  = static_cast<float>(s.pitch);
            f.payload[5]  = static_cast<float>(im.valid ? im.omega : s.omega);
            f.payload[6]  = static_cast<float>(am.valid ? am.altitude : s.y);
            f.payload[7]  = gm.valid ? 1.0f : 0.0f;
            sil_send_frame(sock, f, ap_addr);
        }

        // 5. TELEMETRY -> GCS
        {
            core::SilFrame f;
            f.msg_type    = core::MsgType::TELEMETRY;
            f.sequence_id = seq;
            f.process_id  = core::PID_PLANT;
            f.timestamp_us= static_cast<int64_t>(t * 1e6);
            f.payload[0]  = static_cast<float>(s.x);
            f.payload[1]  = static_cast<float>(s.y);
            f.payload[2]  = static_cast<float>(s.vx);
            f.payload[3]  = static_cast<float>(s.vy);
            f.payload[4]  = static_cast<float>(ac2.thrust);
            f.payload[5]  = static_cast<float>(ac2.elevator);
            f.payload[6]  = (st.y >= 15.0) ? 1.0f : 0.0f;
            f.payload[7]  = static_cast<float>(w.vx);
            sil_send_frame(sock, f, gcs_addr);
        }

        // 6. Log + console
        log.write({t, s.x, s.y, s.vx, s.vy,
                   s.pitch * 180.0 / SIL_PI,
                   ac2.thrust, ac2.elevator, w.vx});

        if (seq % 100 == 0) {
            std::cout << std::fixed
                << "t=" << std::setprecision(1) << t
                << "s  x=" << std::setprecision(1) << s.x
                << "  y=" << std::setprecision(2) << s.y
                << "  T=" << std::setprecision(1) << ac2.thrust
                << "N\n";
        }

        // Protection NaN/divergence
        if (!std::isfinite(drone.getState().y) ||
            !std::isfinite(drone.getState().vx) ||
            std::abs(drone.getState().vx) > 200.0 ||
            std::abs(drone.getState().y)  > 500.0) {
            std::cout << "RESET : divergence detectee a t=" << t << "s\n";
            drone.setState(physics::State{});
        }
        ++seq; t += DT;

        const auto elapsed = std::chrono::steady_clock::now() - t0;
        const auto sleep_time = std::chrono::milliseconds(10) - elapsed;
        if (sleep_time > std::chrono::milliseconds(0))
            std::this_thread::sleep_for(sleep_time);
    }

    sil_close(sock);
    sil_net_cleanup();
    std::cout << "\nPlant node arrete.\n";
    return 0;
}