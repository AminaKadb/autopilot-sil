#include "DynamicsModel.hpp"
#include "EulerIntegrator.hpp"
#include <cmath>
#include <algorithm>

namespace sil {
namespace physics {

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

void DynamicsModel::step(const Command& cmd, const EnvironmentModel& env, double dt)
{
    actuator_.update(cmd.thrust, cmd.elevator, dt);
    const ActuatorOutput& act = actuator_.getOutput();
    Command filtered;
    filtered.thrust   = act.thrust;
    filtered.elevator = act.elevator;
    const WindVector wind = env.getWind();
    state_ = integrator_->step(state_, filtered,
        [this, &wind](const State& s, const Command& c) -> State {
            return computeDerivatives(s, c, wind);
        }, dt);
    state_.pitch = wrapAngle(state_.pitch);
    state_.omega = std::clamp(state_.omega, -2.0, 2.0);
    if (state_.y < cfg_.ground_level) {
        state_.y = cfg_.ground_level;
        state_.vy = 0.0;
        state_.omega = 0.0;
        state_.vx *= 0.95;
    }
}

State DynamicsModel::computeDerivatives(const State& s, const Command& cmd,
                                        const WindVector& wind) const
{
    // ── Modele multirotor 2D ──────────────────────────────────────────────
    // Pas de portance dependant de V² — poussee orientee selon le pitch
    // Stable a toute vitesse, decollage vertical possible
    const double vx_rel = s.vx - wind.vx;
    const double vy_rel = s.vy - wind.vy;
    const double V2 = vx_rel*vx_rel + vy_rel*vy_rel;
    const double V  = std::sqrt(V2);

    // Trainee aerodynamique
    double drag_x = 0.0, drag_y = 0.0;
    if (V > 1e-4) {
        const double drag = 0.5 * cfg_.rho * V2 * cfg_.wing_area * cfg_.cd;
        drag_x = -drag * (vx_rel / V);
        drag_y = -drag * (vy_rel / V);
    }

    // Poussee multirotor : orientee selon le pitch
    const double thrust_x = cmd.thrust * std::sin(s.pitch);
    const double thrust_y = cmd.thrust * std::cos(s.pitch);

    // Accelerations
    const double ax = (thrust_x + drag_x) / cfg_.mass;
    const double ay = (thrust_y + drag_y) / cfg_.mass - cfg_.gravity;

    // Dynamique de rotation avec amortissement
    const double torque = cmd.elevator * cfg_.cm_elevator * 0.5;
    const double alpha  = torque / cfg_.inertia - 2.0 * s.omega;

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