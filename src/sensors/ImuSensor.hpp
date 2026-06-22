#pragma once
#include "ISensor.hpp"
#include <random>
#include <cmath>

namespace sil {
namespace sensors {

/**
 * @brief Mesure IMU simulee.
 *
 * ax, ay : accelerations mesurees dans le repere corps (m/s2)
 *          incluent la gravite — comme une vraie IMU
 * omega  : vitesse angulaire de tangage (rad/s)
 */
struct ImuMeasurement {
    double ax    = 0.0;   // m/s2  acceleration horizontale (repere corps)
    double ay    = 0.0;   // m/s2  acceleration verticale  (repere corps + gravite)
    double omega = 0.0;   // rad/s vitesse angulaire de tangage
    bool   valid = false;
};

/**
 * @brief Parametres de configuration de l'IMU.
 */
struct ImuConfig {
    double hz              = 100.0;  // frequence (meme cadence que la physique)
    double accel_noise_std =   0.3;  // m/s2  bruit gaussien accelerometre
    double gyro_noise_std  =   0.01; // rad/s bruit gaussien gyroscope
    double bias_drift_rate =   0.002;// m/s2 par seconde — derive du biais accelero
    double bias_max        =   0.5;  // m/s2  biais maximum
};

/**
 * @brief Capteur IMU simule (accelerometre + gyroscope).
 *
 * Modele de biais : biais initial nul, derive aleatoire bornee.
 * Le biais est la principale source d'erreur d'integration IMU —
 * c'est ce que l'EKF (couche suivante) est charge d'estimer.
 *
 * Acceleration mesuree :
 *   ax_meas = (dvx/dt) + biais_ax + bruit
 *   ay_meas = (dvy/dt) + g + biais_ay + bruit
 *
 * Note : on derive ax/ay numeriquement depuis les etats successifs
 * car DynamicsModel n'expose pas directement les accelerations.
 */
class ImuSensor : public ISensor {
public:
    explicit ImuSensor(const physics::DynamicsModel& model,
                       const ImuConfig&              cfg = {})
        : model_(model)
        , cfg_(cfg)
        , rng_(std::random_device{}())
        , accel_noise_(0.0, cfg.accel_noise_std)
        , gyro_noise_ (0.0, cfg.gyro_noise_std)
        , bias_noise_ (0.0, cfg.bias_drift_rate)
    {}

    bool update(double dt) override {
        const auto& state = model_.getState();

        // Derivation numerique des accelerations
        double ax_true = (state.vx - prev_vx_) / dt;
        double ay_true = (state.vy - prev_vy_) / dt + cfg_gravity_;

        prev_vx_ = state.vx;
        prev_vy_ = state.vy;

        // Derive du biais (marche aleatoire bornee)
        bias_ax_ = std::clamp(bias_ax_ + bias_noise_(rng_) * dt,
                              -cfg_.bias_max, cfg_.bias_max);
        bias_ay_ = std::clamp(bias_ay_ + bias_noise_(rng_) * dt,
                              -cfg_.bias_max, cfg_.bias_max);

        switch (fault_mode_) {
            case FaultMode::SIGNAL_LOSS:
                measurement_.valid = false;
                return true;

            case FaultMode::FREEZE:
                measurement_.valid = true;
                return true;

            case FaultMode::NOISE_SPIKE:
                measurement_.ax    = ax_true + bias_ax_ + accel_noise_(rng_) * 10.0;
                measurement_.ay    = ay_true + bias_ay_ + accel_noise_(rng_) * 10.0;
                measurement_.omega = state.omega + gyro_noise_(rng_) * 10.0;
                measurement_.valid = true;
                return true;

            case FaultMode::BIAS_DRIFT:
                // Biais qui s'emballe — derive 10x plus vite
                bias_ax_ = std::clamp(bias_ax_ + bias_noise_(rng_) * dt * 10.0,
                                      -cfg_.bias_max * 5, cfg_.bias_max * 5);
                measurement_.ax    = ax_true + bias_ax_ + accel_noise_(rng_);
                measurement_.ay    = ay_true + bias_ay_ + accel_noise_(rng_);
                measurement_.omega = state.omega + gyro_noise_(rng_);
                measurement_.valid = true;
                return true;

            case FaultMode::NONE:
            default:
                measurement_.ax    = ax_true + bias_ax_ + accel_noise_(rng_);
                measurement_.ay    = ay_true + bias_ay_ + accel_noise_(rng_);
                measurement_.omega = state.omega + gyro_noise_(rng_);
                measurement_.valid = true;
                return true;
        }
    }

    void injectFault(FaultMode mode) override {
        fault_mode_ = mode;
    }

    double      getHz()   const override { return cfg_.hz; }
    const char* getName() const override { return "IMU"; }

    const ImuMeasurement& getMeasurement() const { return measurement_; }
    const ImuConfig&      getConfig()      const { return cfg_; }

    // Acces aux biais courants — utile pour valider l'EKF
    double getBiasAx() const { return bias_ax_; }
    double getBiasAy() const { return bias_ay_; }

private:
    const physics::DynamicsModel& model_;
    ImuConfig                     cfg_;

    std::mt19937                     rng_;
    std::normal_distribution<double> accel_noise_;
    std::normal_distribution<double> gyro_noise_;
    std::normal_distribution<double> bias_noise_;

    static constexpr double cfg_gravity_ = 9.81;

    double         prev_vx_  = 0.0;
    double         prev_vy_  = 0.0;
    double         bias_ax_  = 0.0;
    double         bias_ay_  = 0.0;
    ImuMeasurement measurement_;
};

} // namespace sensors
} // namespace sil