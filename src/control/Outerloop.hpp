#pragma once
#include "PIDController.hpp"
#include "../estimation/IEstimator.hpp"
#include <cmath>
#include <algorithm>

namespace sil {
namespace control {

struct OuterLoopConfig {
    // PID de vitesse horizontale : err_vx -> pitch desire
    PIDConfig vx_pid = {
        0.02,    // kp : err=5m/s -> pitch=0.1 rad (~5.7 deg)
        0.002,   // ki
        0.01,    // kd
        -0.15,   // out_min (rad)
         0.15,   // out_max (rad)
        -0.08,   // int_min
         0.08    // int_max
    };

    double vx_setpoint   = 8.0;    // m/s vitesse horizontale cible
    double max_pitch_cmd = 0.15;   // rad (~8.6 deg) — garde cos(pitch) > 0.98
};

/**
 * @brief Boucle externe multirotor : vitesse horizontale -> pitch desire.
 *
 * Architecture multirotor :
 *   - Le THRUST controle l'altitude (via InnerLoop : err_alt + amortissement vy)
 *   - Le PITCH controle la vitesse horizontale (s'incliner = avancer)
 *
 * vx trop faible -> pitch positif (le drone s'incline et avance)
 * vx trop grand  -> pitch negatif (le drone freine)
 *
 * max_pitch_cmd = 0.15 rad garantit thrust vertical >= 98% de la poussee
 * totale (cos(8.6 deg) = 0.989) — l'altitude reste controlable.
 */
class OuterLoop {
public:
    explicit OuterLoop(const OuterLoopConfig& cfg = OuterLoopConfig())
        : cfg_(cfg), vx_pid_(cfg.vx_pid) {}

    double update(const estimation::EstimatedState& state, double dt) {
        const double err_vx = cfg_.vx_setpoint - state.vx;
        pitch_desired_ = vx_pid_.update(err_vx, dt);
        pitch_desired_ = std::clamp(pitch_desired_,
                                    -cfg_.max_pitch_cmd,
                                     cfg_.max_pitch_cmd);
        return pitch_desired_;
    }

    void setVxSetpoint(double vx) { cfg_.vx_setpoint = vx; }

    void reset() { vx_pid_.reset(); pitch_desired_ = 0.0; }

    double               getPitchDesired() const { return pitch_desired_; }
    double               getVxSetpoint()   const { return cfg_.vx_setpoint; }
    const PIDController& getVxPID()        const { return vx_pid_; }

private:
    OuterLoopConfig cfg_;
    PIDController   vx_pid_;
    double          pitch_desired_ = 0.0;
};

} // namespace control
} // namespace sil