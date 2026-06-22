#pragma once
#include "IIntegrator.hpp"
#include "EnvironmentModel.hpp"
#include "ActuatorModel.hpp"
#include <memory>
#include <cmath>
#include <algorithm>

namespace sil {
namespace physics {

/**
 * @brief Paramètres physiques du drone (chargés depuis aircraft.json).
 */
struct AircraftConfig {
    double mass          =  2.0;    // kg
    double inertia       =  0.05;   // kg·m²  (moment d'inertie tangage)
    double wing_area     =  0.25;   // m²
    double cd            =  0.04;   // coefficient de traînée (drag)
    double cl_alpha      =  3.5;    // pente de portance par rad de pitch
    double cm_elevator   =  1.2;    // efficacité gouverne (moment/rad, >0 = nose-up)
    double gravity       =  9.81;   // m/s²
    double rho           =  1.225;  // kg/m³  densité air (std ISA)
    double ground_level  =  0.0;    // m  altitude du sol
};

/**
 * @brief Modèle dynamique 2D d'un drone à voilure fixe simplifiée.
 *
 * États : [x, y, vx, vy, pitch, omega]
 * Entrées (après ActuatorModel) : [thrust, elevator]
 * Perturbation : WindVector depuis EnvironmentModel
 *
 * Équations (repère inertiel, pitch positif nose-up) :
 *
 *   Vitesse relative au vent :
 *     vx_rel = vx - wind.vx
 *     vy_rel = vy - wind.vy
 *     V²     = vx_rel² + vy_rel²
 *
 *   Dynamique translation (2e loi Newton) :
 *     ax = (thrust·cos(pitch) - ½ρV²·S·Cd·cos(AoA)) / m
 *     ay = (thrust·sin(pitch) + ½ρV²·S·Cl(pitch) - m·g) / m
 *
 *   Dynamique rotation :
 *     α  = (Cm_elev · elevator · ½ρV²·S) / I
 *
 *   Contrainte sol :
 *     y ≥ ground_level,  si contact : vy=0, omega=0
 *
 * Intégration : déléguée à IIntegrator (Euler V1, RK4 futur).
 */
class DynamicsModel {
public:
    /**
     * @param cfg          Paramètres aéronef
     * @param integrator   Stratégie d'intégration (ownership transféré)
     */
    explicit DynamicsModel(const AircraftConfig&       cfg        = {},
                           std::unique_ptr<IIntegrator> integrator = nullptr);

    /**
     * @brief Avance la simulation d'un pas dt.
     * @param cmd  Commandes brutes (seront traitées par ActuatorModel)
     * @param env  Modèle environnement (fournit le vent)
     * @param dt   Pas de temps (s)
     */
    void step(const Command&      cmd,
              const EnvironmentModel& env,
              double              dt);

    // --- Accesseurs ---
    const State&          getState()    const { return state_; }
    const ActuatorOutput& getActuator() const { return actuator_.getOutput(); }
    const AircraftConfig& getConfig()   const { return cfg_; }

    void setState(const State& s) { state_ = s; }
    void reset();

private:
    /**
     * @brief Fonction de dérivée f(s, cmd) → ds/dt.
     * Appelée par IIntegrator::step().
     * Encapsule toute la physique aérodynamique.
     */
    State computeDerivatives(const State&         s,
                             const Command&       cmd,
                             const WindVector&    wind) const;

    AircraftConfig               cfg_;
    std::unique_ptr<IIntegrator> integrator_;
    ActuatorModel                actuator_;
    State                        state_;
};

} // namespace physics
} // namespace sil
