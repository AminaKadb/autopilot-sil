#include "DynamicsModel.hpp"
#include "EulerIntegrator.hpp"
#include <cmath>
#include <algorithm>

namespace sil {
namespace physics {

// Normalise un angle dans [-π, π]
static double wrapAngle(double a) {
    while (a >  SIL_PI) a -= 2.0 * SIL_PI;
    while (a < -SIL_PI) a += 2.0 * SIL_PI;
    return a;
}

DynamicsModel::DynamicsModel(const AircraftConfig&        cfg,
                             std::unique_ptr<IIntegrator> integrator)
    : cfg_(cfg)
    , integrator_(integrator ? std::move(integrator)
                             : std::make_unique<EulerIntegrator>())
    , actuator_(ActuatorConfig{})
{}

void DynamicsModel::step(const Command&          cmd,
                         const EnvironmentModel& env,
                         double                  dt)
{
    actuator_.update(cmd.thrust, cmd.elevator, dt);
    const ActuatorOutput& act = actuator_.getOutput();

    Command filtered;
    filtered.thrust   = act.thrust;
    filtered.elevator = act.elevator;

    const WindVector wind = env.getWind();

    state_ = integrator_->step(
        state_,
        filtered,
        [this, &wind](const State& s, const Command& c) -> State {
            return computeDerivatives(s, c, wind);
        },
        dt
    );

    // Normalisation de l'angle de tangage dans [-π, π]
    state_.pitch = wrapAngle(state_.pitch);

    // Contrainte sol
    if (state_.y < cfg_.ground_level) {
        state_.y     = cfg_.ground_level;
        state_.vy    = 0.0;
        state_.omega = 0.0;
        // Amortissement de la vitesse horizontale par friction au sol
        state_.vx *= 0.98;
    }
}

State DynamicsModel::computeDerivatives(const State&      s,
                                        const Command&    cmd,
                                        const WindVector& wind) const
{
    // Vitesse relative au vent
    const double vx_rel = s.vx - wind.vx;
    const double vy_rel = s.vy - wind.vy;
    const double V2     = vx_rel * vx_rel + vy_rel * vy_rel;
    const double V      = std::sqrt(V2);

    // Pression dynamique
    const double q_dyn = 0.5 * cfg_.rho * V2;

    // Angle de tangage normalisé
    const double pitch = s.pitch;

    // --- Traînée : opposée à la vitesse relative ---
    double drag_x = 0.0, drag_y = 0.0;
    if (V > 1e-4) {
        const double drag = q_dyn * cfg_.wing_area * cfg_.cd;
        drag_x = -drag * (vx_rel / V);
        drag_y = -drag * (vy_rel / V);
    }

    // --- Portance : perpendiculaire à V, dirigée vers le haut quand pitch>0 ---
    // Cl_alpha * sin(pitch) est plus physique que Cl_alpha * pitch
    // car sin(pitch) reste borné et correspond à la projection réelle
    double lift_x = 0.0, lift_y = 0.0;
    if (V > 1e-4) {
        const double Cl   = cfg_.cl_alpha * std::sin(pitch);
        const double lift = q_dyn * cfg_.wing_area * Cl;
        // Perpendiculaire à [vx_rel, vy_rel] orientée vers le haut :
        // (-vy_rel, vx_rel) / V pointe "à gauche" du vecteur vitesse
        // Dans notre repère (x=horizontal, y=vertical), pour vx>0, vy≈0 :
        // perpendiculaire = (0, vx_rel)/V → lift vers le haut. Correct.
        lift_x = -lift * (vy_rel / V);
        lift_y =  lift * (vx_rel / V);
    }

    // --- Poussée dans la direction du pitch ---
    const double thrust_x = cmd.thrust * std::cos(pitch);
    const double thrust_y = cmd.thrust * std::sin(pitch);

    // --- Accélérations translation ---
    const double ax = (thrust_x + drag_x + lift_x) / cfg_.mass;
    const double ay = (thrust_y + drag_y + lift_y - cfg_.mass * cfg_.gravity)
                      / cfg_.mass;

    // --- Moment de tangage ---
    // Stabilisation naturelle : moment amorti par la vitesse angulaire
    const double damping = -0.5 * s.omega;   // amortissement gyroscopique simple
    const double moment  = cfg_.cm_elevator * cmd.elevator * q_dyn * cfg_.wing_area
                           + damping;
    const double alpha   = moment / cfg_.inertia;

    State ds;
    ds.x     = s.vx;
    ds.y     = s.vy;
    ds.vx    = ax;
    ds.vy    = ay;
    ds.pitch = s.omega;
    ds.omega = alpha;

    return ds;
}

void DynamicsModel::reset() {
    state_ = State{};
    actuator_.reset();
}

} // namespace physics
} // namespace sil