#pragma once
#include "ISensor.hpp"
#include <random>
#include <array>

namespace sil {
namespace sensors {

/**
 * @brief Mesure altimetre simulee.
 */
struct AltimeterMeasurement {
    double altitude = 0.0;   // m  altitude bruitee (avec latence)
    bool   valid    = false;
};

/**
 * @brief Parametres de configuration de l'altimetre.
 */
struct AltimeterConfig {
    double hz          = 50.0;  // frequence de mise a jour
    double noise_std   =  0.3;  // m  ecart-type bruit gaussien
    double bias        =  0.05; // m  biais constant (offset capteur)
    int    latency_steps = 3;   // pas de retard (ring buffer)
                                // a 50 Hz : 3 pas = 60 ms de latence
};

/**
 * @brief Altimetre simule avec bruit, biais et latence.
 *
 * La latence est modelisee par un ring buffer circulaire :
 * la mesure retournee est celle d'il y a latency_steps pas.
 * Cela simule le temps de traitement du signal ultrason/baro.
 *
 * Pannes supportees : les memes que GPS (via ISensor::fault_mode_)
 */
class Altimeter : public ISensor {
public:
    explicit Altimeter(const physics::DynamicsModel& model,
                       const AltimeterConfig&        cfg = {})
        : model_(model)
        , cfg_(cfg)
        , rng_(std::random_device{}())
        , noise_(0.0, cfg.noise_std)
    {
        // Initialiser le ring buffer a zero
        buffer_.fill(0.0);
    }

    bool update(double dt) override {
        accumulator_ += dt;
        const double period = 1.0 / cfg_.hz;

        if (accumulator_ < period) {
            return false;
        }
        accumulator_ -= period;

        const double true_alt = model_.getState().y;

        switch (fault_mode_) {
            case FaultMode::SIGNAL_LOSS:
                measurement_.valid = false;
                return true;

            case FaultMode::FREEZE:
                measurement_.valid = true;
                return true;

            case FaultMode::NOISE_SPIKE: {
                const double noisy = true_alt + cfg_.bias + noise_(rng_) * 10.0;
                pushBuffer(noisy);
                measurement_.altitude = pullBuffer();
                measurement_.valid    = true;
                return true;
            }

            case FaultMode::BIAS_DRIFT:
                drift_ += 0.005 * period;   // derive de 0.005 m/s
                // fall through
                [[fallthrough]];

            case FaultMode::NONE:
            default: {
                const double noisy = true_alt + cfg_.bias + drift_ + noise_(rng_);
                pushBuffer(noisy);
                measurement_.altitude = pullBuffer();
                measurement_.valid    = true;
                return true;
            }
        }
    }

    void injectFault(FaultMode mode) override {
        fault_mode_ = mode;
        if (mode != FaultMode::BIAS_DRIFT) drift_ = 0.0;
    }

    double      getHz()   const override { return cfg_.hz; }
    const char* getName() const override { return "Altimeter"; }

    const AltimeterMeasurement& getMeasurement() const { return measurement_; }
    const AltimeterConfig&      getConfig()      const { return cfg_; }

private:
    void pushBuffer(double val) {
        buffer_[write_idx_] = val;
        write_idx_ = (write_idx_ + 1) % BUF_SIZE;
    }

    double pullBuffer() {
        // Lire le pas le plus ancien (latency_steps en arriere)
        const int steps = std::min(cfg_.latency_steps, BUF_SIZE - 1);
        int read_idx = (write_idx_ - steps + BUF_SIZE) % BUF_SIZE;
        return buffer_[read_idx];
    }

    static constexpr int BUF_SIZE = 16;  // largeur max du ring buffer

    const physics::DynamicsModel& model_;
    AltimeterConfig               cfg_;

    std::mt19937                     rng_;
    std::normal_distribution<double> noise_;

    double accumulator_ = 0.0;
    double drift_       = 0.0;

    std::array<double, BUF_SIZE> buffer_;
    int write_idx_ = 0;

    AltimeterMeasurement measurement_;
};

} // namespace sensors
} // namespace sil