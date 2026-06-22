#pragma once
#include "IIntegrator.hpp"

namespace sil {
namespace physics {

/**
 * @brief Intégrateur Euler explicite — V1.
 *
 * Méthode : s(t+dt) = s(t) + f(s(t), cmd) * dt
 *
 * Avantages pour la V1 :
 *   - Trivial à déboguer : une seule évaluation de f par pas
 *   - Comportement prévisible et traçable
 *   - Erreur locale O(dt²), globale O(dt)
 *
 * Limitation : accumule une erreur significative à grands dt.
 * Acceptable à 100 Hz (dt = 0.01 s) pour la validation physique.
 *
 * Remplacement futur par RK4 : zéro modification hors de ce fichier.
 */
class EulerIntegrator final : public IIntegrator {
public:
    /**
     * @brief Un pas Euler : s_new = s + f(s, cmd) * dt
     */
    State step(const State&   s,
               const Command& cmd,
               DerivFn        f,
               double         dt) override
    {
        const State ds = f(s, cmd);   // dérivée au point courant

        State s_new;
        s_new.x     = s.x     + ds.x     * dt;
        s_new.y     = s.y     + ds.y     * dt;
        s_new.vx    = s.vx    + ds.vx    * dt;
        s_new.vy    = s.vy    + ds.vy    * dt;
        s_new.pitch = s.pitch + ds.pitch * dt;
        s_new.omega = s.omega + ds.omega * dt;

        return s_new;
    }
};

} // namespace physics
} // namespace sil
