#pragma once
#include "PIDController.hpp"
#include "../estimation/IEstimator.hpp"
#include <cmath>
#include <algorithm>

namespace sil {
namespace control {

struct ControlOutput {
    double thrust   = 0.0;   // N
    double elevator = 0.0;   // rad
};

struct InnerLoopConfig {
    // PID pitch : erreur pitch (rad) -> elevator (rad)
    // ATTENTION : cm_elevator=1.2, inertie=0.05 kg.m2
    // elevator_max = alpha_max * I / (cm_elev * q * S)
    // A V=10m/s : elevator_max pour alpha=5 rad/s2 = 5*0.05/(1.2*15.3) = 0.014 rad
    // On limite a 0.025 rad avec Kp faible
    PIDConfig pitch_pid = {
        0.05,    // kp  : err=0.3rad -> elev=0.015 rad (stable)
        0.002,   // ki
        0.02,    // kd
        -0.025,  // out_min (rad) -- limite physique pour stabilite
         0.025,  // out_max (rad)
        -0.01,   // int_min
         0.01    // int_max
    };

    double thrust_base   = 19.62;  // N  (m*g)
    double thrust_kp_alt =  0.5;   // N/m
    double thrust_kp_vx  =  0.3;   // N/(m/s)  regulation vitesse horizontale
    double vx_target     = 14.0;   // m/s vitesse de croisiere cible
    double thrust_min    =  0.0;
    double thrust_max    = 28.0;
};

/**
 * @brief Boucle interne : pitch desire -> thrust + elevator.
 *
 * Elevator tres limite (< 0.025 rad) pour eviter l'emballement du pitch
 * avec cm_elevator=1.2 et inertie=0.05 kg.m2.
 */
class InnerLoop {
public:
    explicit InnerLoop(const InnerLoopConfig& cfg = InnerLoopConfig())
        : cfg_(cfg), pitch_pid_(cfg.pitch_pid) {}

    ControlOutput update(double                             pitch_desired,
                         const estimation::EstimatedState& state,
                         double                            err_alt,
                         double                            dt)
    {
        // Normaliser le pitch estime dans [-pi, pi]
        double pitch_est = state.pitch;
        while (pitch_est >  SIL_PI) pitch_est -= 2.0 * SIL_PI;
        while (pitch_est < -SIL_PI) pitch_est += 2.0 * SIL_PI;

        const double err_pitch = pitch_desired - pitch_est;
        output_.elevator       = pitch_pid_.update(err_pitch, dt);

        // Thrust : gravite + correction altitude - frein si trop rapide
        const double err_vx    = state.vx - cfg_.vx_target;
        const double thr_alt   = cfg_.thrust_kp_alt * err_alt;
        const double thr_speed = -cfg_.thrust_kp_vx * err_vx;
        output_.thrust = std::clamp(cfg_.thrust_base + thr_alt + thr_speed,
                                    cfg_.thrust_min, cfg_.thrust_max);

        return output_;
    }

    void reset() { pitch_pid_.reset(); }

    const ControlOutput&   getOutput()   const { return output_; }
    const PIDController&   getPitchPID() const { return pitch_pid_; }
    const InnerLoopConfig& getConfig()   const { return cfg_; }

private:
    InnerLoopConfig cfg_;
    PIDController   pitch_pid_;
    ControlOutput   output_;
};

} // namespace control
} // namespace sil