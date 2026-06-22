#pragma once
#include "ISensor.hpp"
#include <random>

namespace sil {
namespace sensors {

/**
 * @brief Mesure GPS simulee.
 */
struct GpsMeasurement {
    double x          = 0.0;   // m  position horizontale bruitee
    double y          = 0.0;   // m  altitude bruitee
    bool   valid      = false;  // false si panne SIGNAL_LOSS
};

/**
 * @brief Parametres de configuration du GPS.
 */
struct GpsConfig {
    double hz          = 10.0;  // frequence de mise a jour
    double noise_std_x =  2.0;  // m  ecart-type bruit position horizontale
    double noise_std_y =  1.5;  // m  ecart-type bruit altitude GPS
};

/**
 * @brief Capteur GPS simule.
 *
 * Modele de bruit : gaussien blanc independant sur x et y.
 * Frequence       : 10 Hz (une mesure toutes les 10 iterations a 100 Hz)
 *
 * Pannes supportees :
 *   SIGNAL_LOSS  → valid=false, derniere position retournee
 *   FREEZE       → position figee a l'instant de l'injection
 *   NOISE_SPIKE  → bruit x10
 *   BIAS_DRIFT   → biais croissant lineairement sur x
 */
class GpsSensor : public ISensor {
public:
    explicit GpsSensor(const physics::DynamicsModel& model,
                       const GpsConfig&              cfg = {})
        : model_(model)
        , cfg_(cfg)
        , rng_(std::random_device{}())
        , noise_x_(0.0, cfg.noise_std_x)
        , noise_y_(0.0, cfg.noise_std_y)
    {}

    /**
     * @brief Met a jour le capteur.
     * @return true si une nouvelle mesure GPS est disponible ce pas.
     */
    bool update(double dt) override {
        accumulator_ += dt;
        const double period = 1.0 / cfg_.hz;

        if (accumulator_ < period) {
            return false;   // pas encore le moment d'une nouvelle mesure
        }
        accumulator_ -= period;

        const auto& state = model_.getState();

        switch (fault_mode_) {
            case FaultMode::SIGNAL_LOSS:
                measurement_.valid = false;
                return true;

            case FaultMode::FREEZE:
                // On garde la derniere mesure valide — rien a faire
                measurement_.valid = true;
                return true;

            case FaultMode::NOISE_SPIKE:
                measurement_.x     = state.x + noise_x_(rng_) * 10.0;
                measurement_.y     = state.y + noise_y_(rng_) * 10.0;
                measurement_.valid = true;
                return true;

            case FaultMode::BIAS_DRIFT:
                bias_x_ += 0.01 * period;   // derive de 0.01 m par seconde
                measurement_.x     = state.x + noise_x_(rng_) + bias_x_;
                measurement_.y     = state.y + noise_y_(rng_);
                measurement_.valid = true;
                return true;

            case FaultMode::NONE:
            default:
                measurement_.x     = state.x + noise_x_(rng_);
                measurement_.y     = state.y + noise_y_(rng_);
                measurement_.valid = true;
                return true;
        }
    }

    void injectFault(FaultMode mode) override {
        fault_mode_ = mode;
        if (mode == FaultMode::BIAS_DRIFT) bias_x_ = 0.0;
    }

    double      getHz()    const override { return cfg_.hz; }
    const char* getName()  const override { return "GPS"; }

    const GpsMeasurement& getMeasurement() const { return measurement_; }
    const GpsConfig&      getConfig()      const { return cfg_; }

private:
    const physics::DynamicsModel& model_;
    GpsConfig                     cfg_;

    std::mt19937                     rng_;
    std::normal_distribution<double> noise_x_;
    std::normal_distribution<double> noise_y_;

    double         accumulator_ = 0.0;
    double         bias_x_      = 0.0;
    GpsMeasurement measurement_;
};

} // namespace sensors
} // namespace sil