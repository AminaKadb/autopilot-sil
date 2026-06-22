/**
 * guidance_test_main.cpp
 * ======================
 * Validation guidage en boucle fermee.
 *
 * Sequence de vol :
 *   Phase 0 : Roulement + rotation + montee forcee (open loop) jusqu'a y=15m
 *   Phase 1 : PID + Guidance actif (Pure Pursuit puis L1)
 *
 * Mission :
 *   WP0 : x=100, y=15  (premier WP apres decollage)
 *   WP1 : x=200, y=22
 *   WP2 : x=350, y=25
 *   WP3 : x=500, y=15
 *   WP4 : x=620, y=5
 *
 * Compilation (depuis la racine) :
 *   g++ -std=c++17 -Wall -O2
 *       -I src/physics -I src/sensors -I src/estimation
 *       -I src/control -I src/guidance
 *       src/guidance/guidance_test_main.cpp src/physics/DynamicsModel.cpp
 *       -o guidance_test.exe
 */

#include "../physics/DynamicsModel.hpp"
#include "../physics/EulerIntegrator.hpp"
#include "../physics/EnvironmentModel.hpp"
#include "../sensors/GpsSensor.hpp"
#include "../sensors/ImuSensor.hpp"
#include "../sensors/Altimeter.hpp"
#include "../estimation/ExtendedKalmanFilter.hpp"
#include "../control/OuterLoop.hpp"
#include "../control/InnerLoop.hpp"
#include "WaypointManager.hpp"
#include "PurePursuit.hpp"
#include "L1Guidance.hpp"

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
using namespace sil::guidance;

// ─── Helpers ──────────────────────────────────────────────────────────────────

static void printBanner(const char* n) {
    std::cout
        << "=======================================================\n"
        << "  SIL Guidance  |  " << n << "\n"
        << "=======================================================\n\n";
}

static void printHeader() {
    std::cout
        << "| t(s)   x     y    y_est  WP  dist   cte  | thrust  elev\n"
        << "| ---------------------------------------------------------\n";
}

static void printRow(double t, double x, double y, double ye,
                     int wp, double d, double cte, double thr, double elev)
{
    std::cout << std::fixed
        << "| " << std::setw(5) << std::setprecision(1) << t
        << "  " << std::setw(6) << std::setprecision(1) << x
        << "  " << std::setw(5) << std::setprecision(1) << y
        << "  " << std::setw(5) << std::setprecision(1) << ye
        << "  WP" << wp
        << "  " << std::setw(5) << std::setprecision(1) << d
        << "  " << std::setw(6) << std::setprecision(2) << cte
        << "  | " << std::setw(5) << std::setprecision(2) << thr
        << "  " << std::setw(6) << std::setprecision(3) << elev
        << "\n";
}

// ─── Decollage open-loop robuste ──────────────────────────────────────────────
// Retourne true quand le drone est en l'air a altitude suffisante

static bool takeoffStep(DynamicsModel& drone, EnvironmentModel& env,
                        GpsSensor& gps, ImuSensor& imu, Altimeter& alt,
                        ExtendedKalmanFilter& ekf, double dt,
                        double& t, int& step,
                        std::ofstream& csv)
{
    const State& s = drone.getState();

    // Phases du decollage :
    // A. Acceleration (pitch=0, elevator=0) jusqu'a V > 12 m/s
    // B. Rotation (elevator=+0.018 rad) jusqu'a pitch = 15 deg
    // C. Maintien elevator neutre -- la portance fait le reste

    double thrust  = 28.0;
    double elevator = 0.0;

    if (s.vx < 12.0 && s.y < 0.5) {
        // Phase A : acceleration pure
        elevator = 0.0;
    } else if (s.pitch < 0.25 && s.y < 1.0) {
        // Phase B : rotation nose-up (15 deg)
        elevator = 0.018;
    } else if (s.y < 15.0) {
        // Phase C : maintien pitch, laisser monter
        // Reduire elevator pour stabiliser
        elevator = std::clamp(-s.pitch * 0.02, -0.01, 0.01);
    } else {
        // Altitude atteinte : fin du decollage
        return true;
    }

    env.update(dt);
    drone.step(Command{thrust, elevator}, env, dt);
    gps.update(dt); imu.update(dt); alt.update(dt);
    const EstimatedState& est = ekf.update(
        SensorBundle{gps.getMeasurement(), imu.getMeasurement(),
                     alt.getMeasurement()}, dt);

    csv << t << "," << s.x << "," << s.y << "," << est.y
        << ",0,0,0,0," << thrust << "," << elevator << "," << s.vx << ",0\n";

    if (step % 100 == 0)
        std::cout << "  t=" << std::fixed << std::setprecision(1) << t
                  << "s  x=" << std::setprecision(1) << s.x
                  << "  y=" << s.y
                  << "  vx=" << s.vx
                  << "  pitch=" << s.pitch*180.0/SIL_PI << "deg\n";

    t += dt; ++step;
    return false;
}

// ─── Simulation avec une loi de guidage ───────────────────────────────────────

static void runSimulation(IGuidanceLaw& law,
                          const std::vector<Waypoint>& mission,
                          const std::string& csv_name)
{
    printBanner(law.getName());
    law.reset();

    AircraftConfig ac;
    ac.mass=2.0; ac.inertia=0.05; ac.wing_area=0.25;
    ac.cd=0.04; ac.cl_alpha=3.5; ac.cm_elevator=1.2;
    ac.gravity=9.81; ac.rho=1.225; ac.ground_level=0.0;

    EnvironmentConfig env_cfg;
    env_cfg.wind_vx=0.0; env_cfg.turbulence_std=0.08;
    env_cfg.gust_magnitude=2.0; env_cfg.gust_period_s=25.0;
    env_cfg.gust_duration_s=2.0;

    DynamicsModel    drone(ac, std::make_unique<EulerIntegrator>());
    EnvironmentModel env(env_cfg);
    drone.setState(State{});

    GpsSensor gps(drone, GpsConfig{10.0, 2.0, 1.5});
    ImuSensor imu(drone, ImuConfig{100.0, 0.3, 0.01, 0.002, 0.5});
    Altimeter alt(drone, AltimeterConfig{50.0, 0.3, 0.05, 3});
    ExtendedKalmanFilter ekf;

    OuterLoop outer;
    InnerLoop inner;

    std::ofstream csv(csv_name);
    csv << "t,x_true,y_true,y_est,wp_index,dist_to_wp,cross_track,"
        << "alt_setpoint,thrust,elevator,vx_true,mission_complete\n";
    csv << std::fixed << std::setprecision(5);

    constexpr double DT      = 0.01;
    constexpr int    PRINT_N = 100;
    constexpr double MAX_SIM = 150.0;

    double t = 0.0; int step_cnt = 0;
    double sum_cte = 0.0; int n_cte = 0;

    // ── Phase 0 : Decollage open-loop ─────────────────────────────────────
    std::cout << "+- Phase 0 : Decollage (open loop jusqu'a y=15m)\n";
    while (t < 60.0) {
        bool done = takeoffStep(drone, env, gps, imu, alt, ekf,
                                DT, t, step_cnt, csv);
        if (done) {
            std::cout << "  => Decollage reussi ! "
                      << "x=" << drone.getState().x
                      << "m  y=" << drone.getState().y
                      << "m  vx=" << drone.getState().vx << "\n\n";
            break;
        }
    }

    // ── Phase 1 : Guidage en boucle fermee ────────────────────────────────
    outer.reset(); inner.reset();
    printHeader();

    while (t < MAX_SIM) {
        env.update(DT);
        gps.update(DT); imu.update(DT); alt.update(DT);

        const EstimatedState& est = ekf.update(
            SensorBundle{gps.getMeasurement(), imu.getMeasurement(),
                         alt.getMeasurement()}, DT);

        const GuidanceOutput go = law.update(est, mission, DT);

        outer.setAltitudeSetpoint(go.altitude_setpoint);
        const double err_alt   = go.altitude_setpoint - est.y;
        const double pitch_cmd = outer.update(est, DT);
        const ControlOutput cmd = inner.update(pitch_cmd, est, err_alt, DT);

        drone.step(Command{cmd.thrust, cmd.elevator}, env, DT);

        const State& s = drone.getState();

        if (s.y > 1.0) { sum_cte += std::abs(go.cross_track_error); ++n_cte; }

        csv << t << "," << s.x << "," << s.y << "," << est.y << ","
            << go.current_wp_index << "," << go.distance_to_wp << ","
            << go.cross_track_error << "," << go.altitude_setpoint << ","
            << cmd.thrust << "," << cmd.elevator << ","
            << s.vx << "," << (go.mission_complete ? 1 : 0) << "\n";

        if (step_cnt % PRINT_N == 0)
            printRow(t, s.x, s.y, est.y, go.current_wp_index,
                     go.distance_to_wp, go.cross_track_error,
                     cmd.thrust, cmd.elevator);

        t += DT; ++step_cnt;

        if (go.mission_complete) {
            std::cout << "\n  Mission complete a t=" << t << "s\n";
            break;
        }
    }

    csv.close();

    const State& sf = drone.getState();
    std::cout
        << "\n=======================================================\n"
        << "  RAPPORT " << law.getName() << "\n"
        << "=======================================================\n"
        << std::fixed << std::setprecision(2)
        << "  Position finale : x=" << sf.x << "m  y=" << sf.y << "m\n"
        << "  CTE moyenne     : "
        << (n_cte > 0 ? sum_cte/n_cte : 0.0) << " m\n"
        << "  Duree           : " << std::setprecision(1) << t << " s\n"
        << "  Log CSV         : " << csv_name << "\n"
        << "=======================================================\n\n";
}

// ─── Main ─────────────────────────────────────────────────────────────────────

int main() {
    WaypointManager mgr;
    mgr.setWaypoints({
        {100.0, 15.0, 0},
        {200.0, 22.0, 1},
        {350.0, 25.0, 2},
        {500.0, 18.0, 3},
        {630.0,  8.0, 4},
    });
    mgr.print();
    std::cout << "\n";

    const auto& mission = mgr.getWaypoints();

    PurePursuit pp(PurePursuitConfig{18.0, 10.0, 11.0, 6.0, 30.0});
    runSimulation(pp, mission, "guidance_pp_log.csv");

    L1Guidance l1(L1Config{22.0, 10.0, 11.0, 6.0, 30.0, 0.3});
    runSimulation(l1, mission, "guidance_l1_log.csv");

    return 0;
}