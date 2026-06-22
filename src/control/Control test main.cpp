/**
 * control_test_main.cpp
 * =====================
 * Validation PID cascade en boucle fermee complete.
 *
 * Sequence :
 *   Phase 0 : Roulement + rotation (open loop) -- necessite vitesse pour portance
 *   Phase 1-N : PID altitude actif en boucle fermee
 *
 * Compilation (depuis la racine autopilot-sil/) :
 *   g++ -std=c++17 -Wall -O2
 *       -I src/physics -I src/sensors -I src/estimation -I src/control
 *       src/control/control_test_main.cpp src/physics/DynamicsModel.cpp
 *       -o control_test.exe
 */

#include "../physics/DynamicsModel.hpp"
#include "../physics/EulerIntegrator.hpp"
#include "../physics/EnvironmentModel.hpp"
#include "../sensors/GpsSensor.hpp"
#include "../sensors/ImuSensor.hpp"
#include "../sensors/Altimeter.hpp"
#include "../estimation/ExtendedKalmanFilter.hpp"
#include "OuterLoop.hpp"
#include "InnerLoop.hpp"

#include <iostream>
#include <fstream>
#include <iomanip>
#include <memory>
#include <cmath>
#include <string>
#include <vector>

using namespace sil::physics;
using namespace sil::sensors;
using namespace sil::estimation;
using namespace sil::control;

static void printBanner() {
    std::cout
        << "=======================================================\n"
        << "  SIL Control Validator  |  PID Cascade Boucle Fermee\n"
        << "=======================================================\n\n";
}

static void printHeader(const std::string& name, double sp) {
    std::cout << "\n+- " << name
              << "  [setpoint=" << std::fixed << std::setprecision(0) << sp << "m]\n"
              << "|  t(s)  y_true  y_est   sp  |  pitch   pitch_d  |"
              << "  thrust  elev  |  err_alt\n"
              << "|  -----------------------------------------------------------------\n";
}

static void printRow(double t, double y_true, double y_est, double sp,
                     double pitch, double pitch_d,
                     double thrust, double elev, double err_alt)
{
    std::cout << std::fixed
        << "|  " << std::setw(5)  << std::setprecision(1) << t
        << "  " << std::setw(5)  << std::setprecision(2) << y_true
        << "  " << std::setw(5)  << std::setprecision(2) << y_est
        << "  " << std::setw(4)  << std::setprecision(0) << sp
        << "  |  " << std::setw(6) << std::setprecision(1) << pitch  * 180.0/SIL_PI
        << "  " << std::setw(6) << std::setprecision(1) << pitch_d * 180.0/SIL_PI
        << "  |  " << std::setw(6) << std::setprecision(2) << thrust
        << "  " << std::setw(5) << std::setprecision(3) << elev
        << "  |  " << std::setw(7) << std::setprecision(3) << err_alt
        << "\n";
}

int main() {
    printBanner();

    // ── Physique ──────────────────────────────────────────────────────────
    AircraftConfig aircraft;
    aircraft.mass         = 2.0;
    aircraft.inertia      = 0.05;
    aircraft.wing_area    = 0.25;
    aircraft.cd           = 0.04;
    aircraft.cl_alpha     = 3.5;
    aircraft.cm_elevator  = 1.2;
    aircraft.gravity      = 9.81;
    aircraft.rho          = 1.225;
    aircraft.ground_level = 0.0;

    EnvironmentConfig env_cfg;
    env_cfg.wind_vx         =  0.0;
    env_cfg.gust_magnitude  =  3.0;
    env_cfg.gust_period_s   = 15.0;
    env_cfg.gust_duration_s =  2.0;
    env_cfg.turbulence_std  =  0.1;

    DynamicsModel    drone(aircraft, std::make_unique<EulerIntegrator>());
    EnvironmentModel env(env_cfg);
    drone.setState(State{});

    // ── Capteurs + EKF ────────────────────────────────────────────────────
    GpsSensor gps(drone, GpsConfig{10.0, 2.0, 1.5});
    ImuSensor imu(drone, ImuConfig{100.0, 0.3, 0.01, 0.002, 0.5});
    Altimeter alt(drone, AltimeterConfig{50.0, 0.3, 0.05, 3});
    ExtendedKalmanFilter ekf;

    // ── Controleurs ───────────────────────────────────────────────────────
    OuterLoop outer;
    InnerLoop inner;

    // ── CSV ───────────────────────────────────────────────────────────────
    std::ofstream csv("control_log.csv");
    csv << "t,y_true,y_est,setpoint,pitch_true,pitch_desired,"
        << "thrust,elevator,err_alt,vx_true,vy_true\n";
    csv << std::fixed << std::setprecision(5);

    constexpr double DT      = 0.01;
    constexpr int    PRINT_N = 50;
    double t        = 0.0;
    int    step_cnt = 0;
    double sum_err  = 0.0, max_err = 0.0;
    int    n_count  = 0;

    // ─────────────────────────────────────────────────────────────────────
    // PHASE 0 : Roulement + rotation (open loop, pas de PID)
    // Objectif : atteindre V > 12 m/s et pitch > 12 deg pour decoller
    // ─────────────────────────────────────────────────────────────────────
    std::cout << "+- Phase 0 : Roulement + rotation (open loop)\n"
              << "|  t(s)  y_true   vx    pitch  thrust  elev\n"
              << "|  -----------------------------------------------\n";

    // Sous-phase A : acceleration (elevator neutre)
    for (int i = 0; i < 300 && t < 3.0; ++i) {
        env.update(DT);
        Command cmd{ 28.0, 0.0 };
        drone.step(cmd, env, DT);
        gps.update(DT); imu.update(DT); alt.update(DT);
        ekf.update(SensorBundle{gps.getMeasurement(),
                                imu.getMeasurement(),
                                alt.getMeasurement()}, DT);
        const State& s = drone.getState();
        csv << t << "," << s.y << "," << ekf.getState().y << ",0,"
            << s.pitch*180.0/SIL_PI << ",0,28,0," << -s.y << ","
            << s.vx << "," << s.vy << "\n";
        if (step_cnt % PRINT_N == 0)
            std::cout << "|  " << std::fixed << std::setprecision(1)
                << std::setw(5) << t << "  "
                << std::setprecision(2) << std::setw(5) << s.y << "  "
                << std::setw(5) << s.vx << "  "
                << std::setw(5) << s.pitch*180.0/SIL_PI << "  "
                << "28.00  0.000\n";
        t += DT; ++step_cnt;
    }

    // Sous-phase B : rotation nose-up -- stopper quand pitch > 15 deg
    for (int i = 0; i < 500; ++i) {
        env.update(DT);
        const double curr_pitch = drone.getState().pitch;
        const double elev_rot = (curr_pitch < 0.262) ? 0.020 : 0.0; // 0.262 rad = 15 deg
        Command cmd{ 28.0, elev_rot };
        drone.step(cmd, env, DT);
        gps.update(DT); imu.update(DT); alt.update(DT);
        ekf.update(SensorBundle{gps.getMeasurement(),
                                imu.getMeasurement(),
                                alt.getMeasurement()}, DT);
        const State& s = drone.getState();
        csv << t << "," << s.y << "," << ekf.getState().y << ",0,"
            << s.pitch*180.0/SIL_PI << ",0,28,0.018," << -s.y << ","
            << s.vx << "," << s.vy << "\n";
        if (step_cnt % PRINT_N == 0)
            std::cout << "|  " << std::fixed << std::setprecision(1)
                << std::setw(5) << t << "  "
                << std::setprecision(2) << std::setw(5) << s.y << "  "
                << std::setw(5) << s.vx << "  "
                << std::setw(5) << s.pitch*180.0/SIL_PI << "  "
                << "28.00  0.018\n";
        t += DT; ++step_cnt;
    }

    const State& s_after_takeoff = drone.getState();
    std::cout << "|\n|  Etat apres rotation : y=" << s_after_takeoff.y
              << "m  vx=" << s_after_takeoff.vx
              << "  pitch=" << s_after_takeoff.pitch*180.0/SIL_PI << " deg\n";

    // ─────────────────────────────────────────────────────────────────────
    // PHASES PID : boucle fermee
    // ─────────────────────────────────────────────────────────────────────
    struct Phase { std::string name; double dur; double sp; };
    const std::vector<Phase> phases = {
        {"1. Montee PID vers 20m",       20.0,  20.0},
        {"2. Tenue 20m + rafales",        15.0,  20.0},
        {"3. Changement setpoint -> 30m", 15.0,  30.0},
        {"4. Descente -> 12m",            15.0,  12.0},
        {"5. Stabilisation finale",       10.0,  12.0},
    };

    outer.reset();
    inner.reset();

    for (const auto& phase : phases) {
        outer.setAltitudeSetpoint(phase.sp);
        printHeader(phase.name, phase.sp);

        const int n_steps = static_cast<int>(phase.dur / DT);

        for (int i = 0; i < n_steps; ++i) {
            env.update(DT);

            gps.update(DT);
            imu.update(DT);
            alt.update(DT);

            const EstimatedState& est = ekf.update(
                SensorBundle{gps.getMeasurement(),
                             imu.getMeasurement(),
                             alt.getMeasurement()}, DT);

            const double err_alt       = phase.sp - est.y;
            const double pitch_desired = outer.update(est, DT);
            const ControlOutput cmd    = inner.update(pitch_desired, est,
                                                       err_alt, DT);

            drone.step(Command{cmd.thrust, cmd.elevator}, env, DT);

            const State& s = drone.getState();

            // Stats (apres 3s de stabilisation)
            if (t > 3.0) {
                const double ea = std::abs(s.y - phase.sp);
                sum_err += ea; ++n_count;
                if (ea > max_err) max_err = ea;
            }

            csv << t << "," << s.y << "," << est.y << "," << phase.sp << ","
                << s.pitch*180.0/SIL_PI << "," << pitch_desired*180.0/SIL_PI << ","
                << cmd.thrust << "," << cmd.elevator << ","
                << err_alt << "," << s.vx << "," << s.vy << "\n";

            if (step_cnt % PRINT_N == 0)
                printRow(t, s.y, est.y, phase.sp,
                         s.pitch, pitch_desired,
                         cmd.thrust, cmd.elevator, err_alt);

            t += DT; ++step_cnt;
        }
    }

    csv.close();

    const State& sf = drone.getState();
    std::cout
        << "\n=======================================================\n"
        << "  RAPPORT PERFORMANCE PID\n"
        << "=======================================================\n"
        << std::fixed
        << "  Erreur altitude moyenne : "
        << std::setprecision(3) << (n_count > 0 ? sum_err/n_count : 0.0) << " m\n"
        << "  Erreur altitude max     : "
        << std::setprecision(3) << max_err << " m\n"
        << "  Etat final :\n"
        << "    y     = " << std::setprecision(2) << sf.y << " m\n"
        << "    vx    = " << sf.vx << " m/s\n"
        << "    pitch = " << sf.pitch * 180.0/SIL_PI << " deg\n"
        << "  Duree : " << std::setprecision(1) << t
        << " s  (" << step_cnt << " pas @ 100 Hz)\n"
        << "  Log : control_log.csv\n"
        << "=======================================================\n";

    return 0;
}