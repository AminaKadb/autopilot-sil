/**
 * estimation_test_main.cpp
 * ========================
 * Validateur couche estimation -- sans UDP, sans PID.
 *
 * Compare en temps reel :
 *   - Etat vrai    (DynamicsModel, jamais accessible a l'autopilote)
 *   - Mesures brutes (GPS, IMU, Altimetre)
 *   - Estimation ComplementaryFilter
 *   - Estimation EKF
 *
 * Scenarios :
 *   1. Vol nominal  : valider la convergence des filtres
 *   2. GPS perdu    : voir la divergence CF vs robustesse EKF
 *   3. IMU bias     : voir l'estimation du biais par l'EKF
 *
 * Sortie : estimation_log.csv
 * Colonnes :
 *   t, x_true, y_true, vx_true, vy_true, pitch_true,
 *   gps_x, gps_y, alt_y,
 *   cf_x, cf_y, cf_vx, cf_vy,
 *   ekf_x, ekf_y, ekf_vx, ekf_vy, ekf_bias_ax,
 *   err_cf_x, err_cf_y, err_ekf_x, err_ekf_y
 *
 * Compilation (depuis la racine autopilot-sil/) :
 *   g++ -std=c++17 -Wall -O2 -I src/physics -I src/sensors -I src/estimation
 *       src/estimation/estimation_test_main.cpp src/physics/DynamicsModel.cpp
 *       -o estimation_test.exe
 */

#include "../physics/DynamicsModel.hpp"
#include "../physics/EulerIntegrator.hpp"
#include "../physics/EnvironmentModel.hpp"
#include "../sensors/GpsSensor.hpp"
#include "../sensors/ImuSensor.hpp"
#include "../sensors/Altimeter.hpp"
#include "ComplementaryFilter.hpp"
#include "ExtendedKalmanFilter.hpp"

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

// ─── Helpers ──────────────────────────────────────────────────────────────────

static void printBanner() {
    std::cout
        << "=======================================================\n"
        << "  SIL Estimation Validator  |  CF vs EKF\n"
        << "=======================================================\n\n";
}

static void printPhaseHeader(const std::string& name) {
    std::cout << "\n+- " << name << "\n"
              << "|  t(s)  y_true  |  CF_y   err_CF  |  EKF_y  err_EKF  | EKF_bias\n"
              << "|  ----------------------------------------------------------------\n";
}

static void printRow(double t,
                     const State&          s,
                     const EstimatedState& cf,
                     const EstimatedState& ekf)
{
    std::cout << std::fixed
        << "|  " << std::setw(5)  << std::setprecision(1) << t
        << "  " << std::setw(5)  << std::setprecision(2) << s.y
        << "  |  " << std::setw(5) << std::setprecision(2) << cf.y
        << "  " << std::setw(6) << std::setprecision(2) << (cf.y  - s.y)
        << "  |  " << std::setw(5) << std::setprecision(2) << ekf.y
        << "  " << std::setw(7) << std::setprecision(2) << (ekf.y - s.y)
        << "  |  " << std::setw(7) << std::setprecision(4) << ekf.bias_ax
        << "\n";
}

// ─── Main ─────────────────────────────────────────────────────────────────────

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
    env_cfg.wind_vx        = 2.0;
    env_cfg.turbulence_std = 0.1;

    DynamicsModel    drone(aircraft, std::make_unique<EulerIntegrator>());
    EnvironmentModel env(env_cfg);
    drone.setState(State{});

    // ── Capteurs ──────────────────────────────────────────────────────────
    GpsSensor gps(drone, GpsConfig{10.0, 2.0, 1.5});
    ImuSensor imu(drone, ImuConfig{100.0, 0.3, 0.01, 0.002, 0.5});
    Altimeter alt(drone, AltimeterConfig{50.0, 0.3, 0.05, 3});

    // ── Filtres ───────────────────────────────────────────────────────────
    ComplementaryFilter  cf(ComplementaryConfig{0.02, 0.05, 0.02});
    ExtendedKalmanFilter ekf;

    // ── CSV ───────────────────────────────────────────────────────────────
    std::ofstream csv("estimation_log.csv");
    csv << "t,x_true,y_true,vx_true,vy_true,pitch_true,"
        << "gps_x,gps_y,alt_y,"
        << "cf_x,cf_y,cf_vx,cf_vy,"
        << "ekf_x,ekf_y,ekf_vx,ekf_vy,ekf_bias_ax,"
        << "err_cf_x,err_cf_y,err_ekf_x,err_ekf_y\n";
    csv << std::fixed << std::setprecision(5);

    // ── Scenarios ─────────────────────────────────────────────────────────
    struct Phase {
        std::string name;
        double dur;
        double thrust;
        double elev;
        FaultMode gps_f;
        FaultMode imu_f;
    };

    const std::vector<Phase> phases = {
        {"1. Decollage + convergence filtres",  8.0, 26.0,  0.15,
         FaultMode::NONE,        FaultMode::NONE       },
        {"2. Vol stabilise nominal",           12.0, 21.0,  0.05,
         FaultMode::NONE,        FaultMode::NONE       },
        {"3. GPS perdu -- CF diverge, EKF tient", 8.0, 21.0, 0.05,
         FaultMode::SIGNAL_LOSS, FaultMode::NONE       },
        {"4. Retour GPS -- reacquisition",      5.0, 21.0,  0.05,
         FaultMode::NONE,        FaultMode::NONE       },
        {"5. IMU bias drift -- EKF estime bias", 7.0, 21.0, 0.05,
         FaultMode::NONE,        FaultMode::BIAS_DRIFT },
        {"6. Retour nominal complet",            5.0, 21.0,  0.05,
         FaultMode::NONE,        FaultMode::NONE       },
    };

    constexpr double DT      = 0.01;
    constexpr int    PRINT_N = 50;

    double t        = 0.0;
    int    step_cnt = 0;

    // Accumulateurs pour rapport statistique
    double sum_err_cf_x = 0, sum_err_cf_y = 0;
    double sum_err_ekf_x= 0, sum_err_ekf_y= 0;
    int    n_nominal = 0;

    for (const auto& phase : phases) {
        gps.injectFault(phase.gps_f);
        imu.injectFault(phase.imu_f);

        printPhaseHeader(phase.name);

        const int n_steps = static_cast<int>(phase.dur / DT);
        Command cmd{ phase.thrust, phase.elev };

        const bool is_nominal = (phase.gps_f == FaultMode::NONE &&
                                  phase.imu_f == FaultMode::NONE);

        for (int i = 0; i < n_steps; ++i) {
            env.update(DT);
            drone.step(cmd, env, DT);

            const State& s = drone.getState();

            gps.update(DT);
            imu.update(DT);
            alt.update(DT);

            const auto& gm = gps.getMeasurement();
            const auto& im = imu.getMeasurement();
            const auto& am = alt.getMeasurement();

            SensorBundle bundle{ gm, im, am };

            const EstimatedState& cf_s  = cf.update(bundle, DT);
            const EstimatedState& ekf_s = ekf.update(bundle, DT);

            // Stats (phases nominales uniquement)
            if (is_nominal) {
                sum_err_cf_x  += std::abs(cf_s.x  - s.x);
                sum_err_cf_y  += std::abs(cf_s.y  - s.y);
                sum_err_ekf_x += std::abs(ekf_s.x - s.x);
                sum_err_ekf_y += std::abs(ekf_s.y - s.y);
                ++n_nominal;
            }

            // CSV
            csv << t << ","
                << s.x << "," << s.y << "," << s.vx << "," << s.vy << ","
                << s.pitch * 180.0 / SIL_PI << ","
                << (gm.valid ? gm.x : -999.0) << ","
                << (gm.valid ? gm.y : -999.0) << ","
                << (am.valid ? am.altitude : -999.0) << ","
                << cf_s.x  << "," << cf_s.y  << ","
                << cf_s.vx << "," << cf_s.vy << ","
                << ekf_s.x << "," << ekf_s.y << ","
                << ekf_s.vx<< "," << ekf_s.vy << ","
                << ekf_s.bias_ax << ","
                << (cf_s.x  - s.x) << "," << (cf_s.y  - s.y) << ","
                << (ekf_s.x - s.x) << "," << (ekf_s.y - s.y) << "\n";

            if (step_cnt % PRINT_N == 0)
                printRow(t, s, cf_s, ekf_s);

            t += DT;
            ++step_cnt;
        }
    }

    csv.close();

    // ── Rapport final ─────────────────────────────────────────────────────
    const double n = (n_nominal > 0) ? n_nominal : 1;
    std::cout
        << "\n=======================================================\n"
        << "  RAPPORT STATISTIQUE (phases nominales)\n"
        << "=======================================================\n"
        << std::fixed << std::setprecision(4)
        << "  CF  - erreur moyenne x : " << sum_err_cf_x  / n << " m\n"
        << "  CF  - erreur moyenne y : " << sum_err_cf_y  / n << " m\n"
        << "  EKF - erreur moyenne x : " << sum_err_ekf_x / n << " m\n"
        << "  EKF - erreur moyenne y : " << sum_err_ekf_y / n << " m\n"
        << "\n"
        << "  EKF biais ax estime : "
        << std::setprecision(5) << ekf.getState().bias_ax << " m/s2\n"
        << "  EKF cov diag [y]    : "
        << std::setprecision(5) << ekf.getCovDiag(1) << "\n"
        << "\n"
        << "  Duree : " << std::setprecision(1) << t
        << " s  (" << step_cnt << " pas @ 100 Hz)\n"
        << "  Log CSV : estimation_log.csv\n"
        << "=======================================================\n";

    return 0;
}