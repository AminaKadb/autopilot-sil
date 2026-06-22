#pragma once
#include <algorithm>

namespace sil {
namespace physics {

/**
 * @brief Paramètres physiques des actionneurs.
 */
struct ActuatorConfig {
    // Moteur (poussée)
    double thrust_min    =  0.0;    // N
    double thrust_max    = 30.0;    // N
    double thrust_tau    =  0.05;   // s  constante de temps (lag 1er ordre)

    // Gouverne de profondeur (elevator)
    double elevator_min  = -0.35;   // rad (~-20°)
    double elevator_max  =  0.35;   // rad (~+20°)
    double elevator_tau  =  0.02;   // s
};

/**
 * @brief Sorties actionneurs après saturation et lag.
 * Ce sont les valeurs réellement appliquées à DynamicsModel.
 */
struct ActuatorOutput {
    double thrust   = 0.0;   // N  — valeur filtrée
    double elevator = 0.0;   // rad — valeur filtrée
};

/**
 * @brief Modèle d'actionneur : saturation + filtre passe-bas 1er ordre.
 *
 * Le lag modélise l'inertie mécanique du moteur et de la servo.
 * Équation : y(t+dt) = y(t) + (u_sat - y(t)) / tau * dt
 *
 * Sans lag (tau→0) : réponse instantanée (cas idéal).
 * Avec lag         : amortit les commandes brusques — plus réaliste.
 */
class ActuatorModel {
public:
    explicit ActuatorModel(const ActuatorConfig& cfg = {})
        : cfg_(cfg)
    {
        output_.thrust   = 0.0;
        output_.elevator = 0.0;
    }

    /**
     * @brief Met à jour les actionneurs.
     * @param cmd_thrust    Commande brute de poussée (N)
     * @param cmd_elevator  Commande brute de gouverne (rad)
     * @param dt            Pas de temps (s)
     * @return              Sortie filtrée appliquée à la physique
     */
    const ActuatorOutput& update(double cmd_thrust,
                                 double cmd_elevator,
                                 double dt)
    {
        // 1. Saturation
        const double sat_thrust   = std::clamp(cmd_thrust,
                                               cfg_.thrust_min,
                                               cfg_.thrust_max);
        const double sat_elevator = std::clamp(cmd_elevator,
                                               cfg_.elevator_min,
                                               cfg_.elevator_max);

        // 2. Lag premier ordre : y += (u - y) * dt / tau
        //    Protection : si tau très petit, on colle directement à la valeur
        constexpr double tau_min = 1e-6;

        if (cfg_.thrust_tau > tau_min) {
            output_.thrust += (sat_thrust - output_.thrust)
                              * dt / cfg_.thrust_tau;
        } else {
            output_.thrust = sat_thrust;
        }

        if (cfg_.elevator_tau > tau_min) {
            output_.elevator += (sat_elevator - output_.elevator)
                                * dt / cfg_.elevator_tau;
        } else {
            output_.elevator = sat_elevator;
        }

        return output_;
    }

    const ActuatorOutput&  getOutput() const { return output_; }
    const ActuatorConfig&  getConfig() const { return cfg_; }

    void reset() {
        output_.thrust   = 0.0;
        output_.elevator = 0.0;
    }

private:
    ActuatorConfig cfg_;
    ActuatorOutput output_;
};

} // namespace physics
} // namespace sil
