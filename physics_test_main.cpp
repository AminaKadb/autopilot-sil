/**
 * physics_test_main.cpp
 * =====================
 * Validateur physique autonome — sans UDP, sans capteurs.
 *
 * Sequence de vol (voilure fixe — decollage type avion) :
 *   1. Roulement     : poussee forte, elevator neutre -> acceleration horizontale
 *   2. Rotation      : elevator positif -> pitch monte -> portance s'installe
 *   3. Montee        : drone quitte le sol, monte en altitude
 *   4. Croisiere     : altitude stabilisee, vent constant + rafales
 *   5. Descente      : poussee reduite, elevator negatif
 *   6. Coupure moteur: chute libre -> contrainte sol
 *
 * Sortie console + physics_log.csv
 *
 * Compilation (depuis la racine du projet) :
 *   mkdir build && cd build
 *   cmake .. -DCMAKE_BUILD_TYPE=Release
 *   cmake --build .
 */

#include "DynamicsModel.hpp"
#include "EulerIntegrator.hpp"
#include "EnvironmentModel.hpp"

#include <iostream>
#include <fstream>
#include <iomanip>
#include <memory>
#include <cmath>
#include <string>
#include <vector>

using namespace sil::physics;

struct FlightPhase {
    std::string name;
    double      duration_s;
    double      thrust;     // N
    double      elevator;   // rad (>0 = nose-up)
};

static void printBanner() {
    std::cout
        << "=======================================================\n"
        << "  SIL Physics Validator  |  UAV 2D  |  Euler 100 Hz\n"
        << "=======================================================\n\n";
}

static void printPhase(const FlightPhase& p) {
    std::cout << "\n[PHASE] " << p.name
              << "  (" << p.duration_s << " s"
              << "  T=" << p.thrust << " N"
              << "  elev=" << std::fixed << std::setprecision(2)
              << p.elevator * 180.0 / SIL_PI << " deg)\n"
              << "  t(s)   x(m)    y(m)    vx      vy    pitch(deg)  thrust_act\n"
              << "  ---------------------------------------------------------------\n";
}

static void printRow(double t, const State& s, const ActuatorOutput& a) {
    std::cout << std::fixed
              << "  " << std::setw(5)  << std::setprecision(1) << t
              << "  " << std::setw(7)  << std::setprecision(2) << s.x
              << "  " << std::setw(6)  << std::setprecision(2) << s.y
              << "  " << std::setw(6)  << std::setprecision(2) << s.vx
              << "  " << std::setw(6)  << std::setprecision(2) << s.vy
              << "  " << std::setw(9)  << std::setprecision(2) << s.pitch * 180.0 / SIL_PI
              << "  " << std::setw(8)  << std::setprecision(2) << a.thrust
              << "\n";
}

int main() {
    printBanner();

    // ── Configuration aéronef ──────────────────────────────────────────────
    AircraftConfig aircraft;
    aircraft.mass          = 2.0;
    aircraft.inertia       = 0.05;
    aircraft.wing_area     = 0.25;
    aircraft.cd            = 0.04;
    aircraft.cl_alpha      = 3.5;
    aircraft.cm_elevator   = 1.2;    // >0 = nose-up
    aircraft.gravity       = 9.81;
    aircraft.rho           = 1.225;
    aircraft.ground_level  = 0.0;

    // ── Configuration environnement ───────────────────────────────────────
    EnvironmentConfig env_cfg;
    env_cfg.wind_vx          =  3.0;
    env_cfg.wind_vy          =  0.0;
    env_cfg.gust_magnitude   =  4.0;
    env_cfg.gust_period_s    = 12.0;
    env_cfg.gust_duration_s  =  2.0;
    env_cfg.turbulence_std   =  0.15;

    // ── Instanciation ─────────────────────────────────────────────────────
    // Pour passer a RK4 en V2 : remplacer EulerIntegrator par RK4Integrator
    auto integrator = std::make_unique<EulerIntegrator>();
    DynamicsModel    drone(aircraft, std::move(integrator));
    EnvironmentModel env(env_cfg);

    drone.setState(State{});

    // ── Phases de vol ─────────────────────────────────────────────────────
    const std::vector<FlightPhase> phases = {
        {"1. Roulement au sol",        3.0,   28.0,   0.00 },
        {"2. Rotation (nose-up)",      2.0,   28.0,   0.22 },
        {"3. Montee initiale",         5.0,   26.0,   0.18 },
        {"4. Montee stabilisee",       8.0,   23.0,   0.10 },
        {"5. Croisiere + rafales",    10.0,   21.0,   0.05 },
        {"6. Virage / redressement",   4.0,   22.0,  -0.08 },
        {"7. Descente planee",         6.0,   13.0,  -0.10 },
        {"8. Coupure moteur",          4.0,    0.0,   0.00 },
    };

    constexpr double DT      = 0.01;
    constexpr int    PRINT_N = 50;

    std::ofstream csv("physics_log.csv");
    csv << "t,x,y,vx,vy,pitch_deg,omega,thrust_act,elevator_act,wind_vx,wind_vy\n";
    csv << std::fixed << std::setprecision(5);

    double t        = 0.0;
    int    step_cnt = 0;
    double max_alt  = 0.0;

    for (const auto& phase : phases) {
        printPhase(phase);

        const int n_steps = static_cast<int>(phase.duration_s / DT);
        Command cmd{ phase.thrust, phase.elevator };

        for (int i = 0; i < n_steps; ++i) {
            env.update(DT);
            drone.step(cmd, env, DT);

            const State&          s = drone.getState();
            const ActuatorOutput& a = drone.getActuator();
            const WindVector      w = env.getWind();

            if (s.y > max_alt) max_alt = s.y;

            csv << t << ","
                << s.x << "," << s.y << ","
                << s.vx << "," << s.vy << ","
                << s.pitch * 180.0 / SIL_PI << ","
                << s.omega << ","
                << a.thrust << "," << a.elevator << ","
                << w.vx << "," << w.vy << "\n";

            if (step_cnt % PRINT_N == 0)
                printRow(t, s, a);

            t += DT;
            ++step_cnt;
        }
    }

    csv.close();

    const State& sf = drone.getState();
    std::cout
        << "\n=======================================================\n"
        << "  RAPPORT FINAL\n"
        << "=======================================================\n"
        << "  Duree totale   : " << std::fixed << std::setprecision(1)
        << t << " s  (" << step_cnt << " pas @ 100 Hz)\n"
        << "  Altitude max   : " << std::setprecision(2) << max_alt << " m\n"
        << "  Etat final :\n"
        << "    x     = " << sf.x  << " m\n"
        << "    y     = " << sf.y  << " m\n"
        << "    vx    = " << sf.vx << " m/s\n"
        << "    vy    = " << sf.vy << " m/s\n"
        << "    pitch = " << sf.pitch * 180.0 / SIL_PI << " deg\n"
        << "  Log CSV : physics_log.csv\n"
        << "=======================================================\n";

    return 0;
}