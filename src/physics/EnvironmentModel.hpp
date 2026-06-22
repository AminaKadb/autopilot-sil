#pragma once
#include "IIntegrator.hpp"
#include <cmath>
#include <random>

namespace sil {
namespace physics {

/**
 * @brief Paramètres de configuration de l'environnement.
 * Chargés depuis environment.json (ConfigLoader) — valeurs par défaut ici.
 */
struct EnvironmentConfig {
    // Vent constant
    double wind_vx       = 2.0;   // m/s horizontal
    double wind_vy       = 0.0;   // m/s vertical

    // Rafales
    double gust_magnitude  = 5.0;   // m/s amplitude max
    double gust_period_s   = 8.0;   // s entre deux rafales
    double gust_duration_s = 1.5;   // s durée d'une rafale

    // Turbulences (bruit gaussien sur la vitesse du vent)
    double turbulence_std  = 0.3;   // m/s écart-type
};

/**
 * @brief Vitesse du vent exposée à DynamicsModel pour chaque pas.
 */
struct WindVector {
    double vx = 0.0;   // m/s
    double vy = 0.0;   // m/s
};

/**
 * @brief Modèle environnemental : vent constant + rafales + turbulences.
 *
 * Modèle de rafale : sinusoïde temporelle activée périodiquement.
 * Turbulences      : bruit gaussien blanc (Dryden simplifié).
 *
 * Le modèle est sans état externe — mise à jour via update(dt).
 */
class EnvironmentModel {
public:
    explicit EnvironmentModel(const EnvironmentConfig& cfg = {})
        : cfg_(cfg)
        , rng_(42)                              // seed fixe → reproductible
        , noise_dist_(0.0, cfg.turbulence_std)
    {}

    /**
     * @brief Avance le modèle d'un pas de temps.
     * @param dt  Pas de temps (s)
     */
    void update(double dt) {
        time_ += dt;

        // --- Rafale ---
        // Periode : une rafale toutes les gust_period_s secondes
        const double phase = std::fmod(time_, cfg_.gust_period_s);
        if (phase < cfg_.gust_duration_s) {
            // Enveloppe sinusoïdale sur la durée de la rafale
            const double env = std::sin(SIL_PI * phase / cfg_.gust_duration_s);
            gust_vx_ = cfg_.gust_magnitude * env;
        } else {
            gust_vx_ = 0.0;
        }
        gust_vy_ = 0.0;   // rafales horizontales uniquement (V1)

        // --- Turbulences ---
        turb_vx_ = noise_dist_(rng_);
        turb_vy_ = noise_dist_(rng_);
    }

    /**
     * @brief Retourne le vecteur vent total pour ce pas de temps.
     */
    WindVector getWind() const {
        return {
            cfg_.wind_vx + gust_vx_ + turb_vx_,
            cfg_.wind_vy + gust_vy_ + turb_vy_
        };
    }

    double getTime() const { return time_; }

    const EnvironmentConfig& getConfig() const { return cfg_; }

private:
    EnvironmentConfig cfg_;

    double time_    = 0.0;
    double gust_vx_ = 0.0;
    double gust_vy_ = 0.0;
    double turb_vx_ = 0.0;
    double turb_vy_ = 0.0;

    std::mt19937                       rng_;
    std::normal_distribution<double>   noise_dist_;
};

} // namespace physics
} // namespace sil