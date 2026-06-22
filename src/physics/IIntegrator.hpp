#pragma once
#include <functional>
#include <cmath>

// Constante pi portable — M_PI n'est pas standard C++ (absent sous MSVC sans _USE_MATH_DEFINES)
#ifndef SIL_PI
#  ifdef M_PI
#    define SIL_PI M_PI
#  else
#    define SIL_PI 3.14159265358979323846
#  endif
#endif

namespace sil {
namespace physics {

/**
 * @brief État cinématique 2D complet du drone.
 *
 * Coordonnées dans le repère inertiel NED simplifié :
 *   x   → position horizontale (m)
 *   y   → altitude (m, positif vers le haut)
 *   vx  → vitesse horizontale (m/s)
 *   vy  → vitesse verticale (m/s)
 *   pitch  → angle de tangage (rad, positif nose-up)
 *   omega  → vitesse angulaire de tangage (rad/s)
 */
struct State {
    double x     = 0.0;
    double y     = 0.0;
    double vx    = 0.0;
    double vy    = 0.0;
    double pitch = 0.0;
    double omega = 0.0;
};

/**
 * @brief Commandes envoyées aux actionneurs.
 *
 *   thrust   → poussée moteur (N), avant saturation ActuatorModel
 *   elevator → commande gouverne de profondeur (rad), [-max, +max]
 */
struct Command {
    double thrust   = 0.0;
    double elevator = 0.0;
};

/**
 * @brief Interface abstraite pour les intégrateurs numériques.
 *
 * Principe : DynamicsModel ne connaît pas l'intégrateur concret.
 * Remplacer EulerIntegrator par RK4Integrator = changer une seule
 * ligne dans plant_main.cpp, aucun autre fichier modifié.
 *
 * @param DerivFn  Fonction f(state, cmd) → dState/dt
 *                 Fournie par DynamicsModel, encapsule la physique.
 */
class IIntegrator {
public:
    using DerivFn = std::function<State(const State&, const Command&)>;

    virtual ~IIntegrator() = default;

    /**
     * @brief Avance l'état d'un pas de temps dt.
     * @param s    État courant
     * @param cmd  Commandes actionneurs
     * @param f    Fonction de dérivée fournie par DynamicsModel
     * @param dt   Pas de temps (s)
     * @return     Nouvel état après intégration
     */
    virtual State step(const State&   s,
                       const Command& cmd,
                       DerivFn        f,
                       double         dt) = 0;
};

} // namespace physics
} // namespace sil