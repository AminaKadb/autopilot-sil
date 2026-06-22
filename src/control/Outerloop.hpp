#pragma once
#include "PIDController.hpp"
#include "../estimation/IEstimator.hpp"
#include <cmath>
#include <algorithm>

namespace sil {
namespace control {

struct OuterLoopConfig {
    PIDConfig alt_pid = {
        0.003,   // kp : err=20m -> pitch=0.06 rad (~3.4 deg)
        0.0005,  // ki
        0.002,   // kd
        -0.20,   // out_min (rad)
         0.20,   // out_max (rad)
        -0.10,   // int_min
         0.10    // int_max
    };

    double altitude_setpoint = 20.0;
    double max_pitch_cmd     =  0.20;   // rad (~11 deg)
};

/**
 * @brief Boucle externe : altitude -> pitch desire.
 * Gains reduits pour rester dans la plage stable du pitch.
 */
class OuterLoop {
public:
    explicit OuterLoop(const OuterLoopConfig& cfg = OuterLoopConfig())
        : cfg_(cfg), alt_pid_(cfg.alt_pid) {}

    double update(const estimation::EstimatedState& state, double dt) {
        const double err_alt = cfg_.altitude_setpoint - state.y;
        pitch_desired_ = alt_pid_.update(err_alt, dt);
        pitch_desired_ = std::clamp(pitch_desired_,
                                    -cfg_.max_pitch_cmd,
                                     cfg_.max_pitch_cmd);
        return pitch_desired_;
    }

    void setAltitudeSetpoint(double alt) { cfg_.altitude_setpoint = alt; }
    void reset() { alt_pid_.reset(); pitch_desired_ = 0.0; }

    double               getPitchDesired() const { return pitch_desired_; }
    double               getAltSetpoint()  const { return cfg_.altitude_setpoint; }
    const PIDController& getAltPID()       const { return alt_pid_; }

private:
    OuterLoopConfig cfg_;
    PIDController   alt_pid_;
    double          pitch_desired_ = 0.0;
};

} // namespace control
} // namespace sil