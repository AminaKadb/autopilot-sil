/**
 * sensors_test_main.cpp
 * =====================
 * Validateur de la couche capteurs - sans UDP, sans PID.
 *
 * Ce programme :
 *   1. Fait voler le drone (physique Euler) sur un scenario simple
 *   2. Lit les mesures de chaque capteur a sa frequence propre
 *   3. Compare mesure vs verite terrain (erreur = mesure - vrai)
 *   4. Teste les modes de panne (SIGNAL_LOSS, FREEZE, NOISE_SPIKE, BIAS_DRIFT)
 *   5. Exporte sensors_log.csv pour analyse
 *
 * Colonnes CSV :
 *   t, x_true, y_true, vx_true, pitch_true,
 *   gps_x, gps_y, gps_valid,
 *   imu_ax, imu_ay, imu_omega, imu_valid, imu_bias_ax,
 *   alt_y, alt_valid,
 *   err_gps_x, err_gps_y, err_alt
 */

#include "../physics/DynamicsModel.hpp"
#include "../physics/EulerIntegrator.hpp"
#include "../physics/EnvironmentModel.hpp"
#include "GpsSensor.hpp"
#include "ImuSensor.hpp"
#include "Altimeter.hpp"

#include <iostream>
#include <fstream>
#include <iomanip>
#include <memory>
#include <cmath>
#include <string>
#include <vector>

using namespace sil::physics;
using namespace sil::sensors;

// --- Helpers ------------------------------------------------------------------

static void printBanner() {
    std::cout
        << "=======================================================\n"
        << "  SIL Sensors Validator  |  GPS + IMU + Altimeter\n"
        << "=======================================================\n\n";
}

static void printSectionHeader(const std::string& title) {
    std::cout << "\n+- " << title << "\n"
              << "|  t(s)   GPS_x   GPS_y  |  IMU_ay  omega  bias_ax |  ALT_y   err\n"
              << "|  -------------------------------------------------------------\n";
}

static void printRow(double t,
                     const State&              s,
                     const GpsMeasurement&     gps,
                     const ImuMeasurement&     imu,
                     const AltimeterMeasurement& alt,
                     double                    bias_ax)
{
    std::cout << std::fixed
        << "|  " << std::setw(5)  << std::setprecision(1) << t
        << "  " << std::setw(6)  << std::setprecision(1)
                << (gps.valid ? gps.x : std::numeric_limits<double>::quiet_NaN())
        << "  " << std::setw(5)  << std::setprecision(1)
                << (gps.valid ? gps.y : std::numeric_limits<double>::quiet_NaN())
        << "  |  " << std::setw(6) << std::setprecision(2)
                << (imu.valid ? imu.ay : 0.0)
        << "  " << std::setw(6) << std::setprecision(3)
                << (imu.valid ? imu.omega : 0.0)
        << "  " << std::setw(6) << std::setprecision(3) << bias_ax
        << "  |  " << std::setw(5) << std::setprecision(2)
                << (alt.valid ? alt.altitude : 0.0)
        << "  " << std::setw(6) << std::setprecision(2)
                << (alt.valid ? alt.altitude - s.y : 0.0)
        << "\n";
}

// --- Main ---------------------------------------------------------------------

int main() {
    printBanner();

    // -- Physique ----------------------------------------------------------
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

    // -- Capteurs ----------------------------------------------------------
    GpsConfig gps_cfg;
    gps_cfg.hz          = 10.0;
    gps_cfg.noise_std_x =  2.0;
    gps_cfg.noise_std_y =  1.5;

    ImuConfig imu_cfg;
    imu_cfg.hz              = 100.0;
    imu_cfg.accel_noise_std =   0.3;
    imu_cfg.gyro_noise_std  =   0.01;
    imu_cfg.bias_drift_rate =   0.002;

    AltimeterConfig alt_cfg;
    alt_cfg.hz            = 50.0;
    alt_cfg.noise_std     =  0.3;
    alt_cfg.bias          =  0.05;
    alt_cfg.latency_steps =  3;

    GpsSensor  gps(drone, gps_cfg);
    ImuSensor  imu(drone, imu_cfg);
    Altimeter  alt(drone, alt_cfg);

    // -- CSV ---------------------------------------------------------------
    std::ofstream csv("sensors_log.csv");
    csv << "t,x_true,y_true,vx_true,pitch_deg_true,"
        << "gps_x,gps_y,gps_valid,"
        << "imu_ax,imu_ay,imu_omega,imu_valid,imu_bias_ax,"
        << "alt_y,alt_valid,"
        << "err_gps_x,err_gps_y,err_alt\n";
    csv << std::fixed << std::setprecision(5);

    // -- Scenario de vol ---------------------------------------------------
    struct Phase { std::string name; double dur; double thrust; double elev;
                   FaultMode gps_fault; FaultMode imu_fault; FaultMode alt_fault; };

    const std::vector<Phase> phases = {
        {"Nominal - roulement + decollage", 10.0, 26.0,  0.15,
         FaultMode::NONE, FaultMode::NONE, FaultMode::NONE},

        {"Nominal - vol stabilise",         10.0, 21.0,  0.05,
         FaultMode::NONE, FaultMode::NONE, FaultMode::NONE},

        {"PANNE : GPS signal lost",          5.0, 21.0,  0.05,
         FaultMode::SIGNAL_LOSS, FaultMode::NONE, FaultMode::NONE},

        {"PANNE : IMU bias drift",           5.0, 21.0,  0.05,
         FaultMode::NONE, FaultMode::BIAS_DRIFT, FaultMode::NONE},

        {"PANNE : Altimeter noise spike",    5.0, 21.0,  0.05,
         FaultMode::NONE, FaultMode::NONE, FaultMode::NOISE_SPIKE},

        {"Retour nominal",                   5.0, 21.0,  0.05,
         FaultMode::NONE, FaultMode::NONE, FaultMode::NONE},
    };

    constexpr double DT      = 0.01;
    constexpr int    PRINT_N = 50;

    double t        = 0.0;
    int    step_cnt = 0;

    // Stats pour validation
    double sum_err_gps_x = 0.0, sum_err_gps_y = 0.0, sum_err_alt = 0.0;
    int    n_gps = 0, n_alt = 0;

    for (const auto& phase : phases) {
        // Injection des pannes
        gps.injectFault(phase.gps_fault);
        imu.injectFault(phase.imu_fault);
        alt.injectFault(phase.alt_fault);

        printSectionHeader(phase.name);

        const int n_steps = static_cast<int>(phase.dur / DT);
        Command cmd{ phase.thrust, phase.elev };

        for (int i = 0; i < n_steps; ++i) {
            env.update(DT);
            drone.step(cmd, env, DT);

            const State& s = drone.getState();

            bool gps_new = gps.update(DT);
            imu.update(DT);
            bool alt_new = alt.update(DT);

            const auto& gm = gps.getMeasurement();
            const auto& im = imu.getMeasurement();
            const auto& am = alt.getMeasurement();

            // Accumulation stats (phase nominale uniquement)
            if (phase.gps_fault == FaultMode::NONE && gps_new && gm.valid) {
                sum_err_gps_x += std::abs(gm.x - s.x);
                sum_err_gps_y += std::abs(gm.y - s.y);
                ++n_gps;
            }
            if (phase.alt_fault == FaultMode::NONE && alt_new && am.valid) {
                sum_err_alt += std::abs(am.altitude - s.y);
                ++n_alt;
            }

            // CSV (chaque pas)
            csv << t << "," << s.x << "," << s.y << ","
                << s.vx << "," << s.pitch * 180.0 / SIL_PI << ","
                << (gm.valid ? gm.x : -999.0) << ","
                << (gm.valid ? gm.y : -999.0) << ","
                << (gm.valid ? 1 : 0) << ","
                << (im.valid ? im.ax : -999.0) << ","
                << (im.valid ? im.ay : -999.0) << ","
                << (im.valid ? im.omega : -999.0) << ","
                << (im.valid ? 1 : 0) << ","
                << imu.getBiasAx() << ","
                << (am.valid ? am.altitude : -999.0) << ","
                << (am.valid ? 1 : 0) << ","
                << (gm.valid ? gm.x - s.x : -999.0) << ","
                << (gm.valid ? gm.y - s.y : -999.0) << ","
                << (am.valid ? am.altitude - s.y : -999.0) << "\n";

            // Console (decimee, uniquement quand au moins un capteur est nouveau)
            if (step_cnt % PRINT_N == 0)
                printRow(t, s, gm, im, am, imu.getBiasAx());

            t += DT;
            ++step_cnt;
        }
    }

    csv.close();

    // -- Rapport statistique -----------------------------------------------
    std::cout
        << "\n=======================================================\n"
        << "  RAPPORT STATISTIQUE (phases nominales)\n"
        << "=======================================================\n"
        << std::fixed << std::setprecision(4)
        << "  GPS  - erreur moyenne x : "
        << (n_gps > 0 ? sum_err_gps_x / n_gps : 0.0) << " m"
        << "  (cible : ~" << gps_cfg.noise_std_x * 0.8 << " m)\n"
        << "  GPS  - erreur moyenne y : "
        << (n_gps > 0 ? sum_err_gps_y / n_gps : 0.0) << " m"
        << "  (cible : ~" << gps_cfg.noise_std_y * 0.8 << " m)\n"
        << "  ALT  - erreur moyenne   : "
        << (n_alt > 0 ? sum_err_alt / n_alt : 0.0) << " m"
        << "  (cible : ~" << alt_cfg.noise_std * 0.8 << " m)\n"
        << "  IMU  - biais final ax   : "
        << imu.getBiasAx() << " m/s2\n"
        << "\n"
        << "  Duree totale : " << std::setprecision(1) << t << " s"
        << "  (" << step_cnt << " pas @ 100 Hz)\n"
        << "  Log CSV : sensors_log.csv\n"
        << "=======================================================\n";

    return 0;
}