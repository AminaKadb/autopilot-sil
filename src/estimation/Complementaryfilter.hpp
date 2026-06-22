#pragma once
#include "IEstimator.hpp"
#include <cmath>

namespace sil {
namespace estimation {

/**
 * @brief Parametres du filtre complementaire.
 */
struct ComplementaryConfig {
    // Coefficient de fusion position (0=IMU pur, 1=GPS pur)
    // Plus alpha est petit, plus on fait confiance a l'integration IMU
    double alpha_pos  = 0.02;  // correction GPS sur position
    double alpha_alt  = 0.05;  // correction altimetre sur altitude
    double alpha_vel  = 0.02;  // correction sur vitesse (depuis GPS diff)
};

/**
 * @brief Filtre complementaire — V1 de l'estimation d'etat.
 *
 * Principe :
 *   - Propagation haute frequence (100 Hz) : integration des accelerations IMU
 *   - Correction basse frequence : fusion avec GPS (10 Hz) et altimetre (50 Hz)
 *
 * Formule generale :
 *   x_est = (1 - alpha) * x_imu + alpha * x_gps
 *
 * Avantages : simple, stable, facile a debugger
 * Limitations : ne compense pas le biais IMU (-> EKF pour ca)
 *
 * Ordre des operations par pas dt :
 *   1. Propagation : integrer ax/ay IMU -> mettre a jour vx, vy, x, y
 *   2. Correction  : si GPS dispo, fusionner avec alpha_pos
 *   3. Correction  : si Altimetre dispo, fusionner avec alpha_alt
 */
class ComplementaryFilter : public IEstimator {
public:
    explicit ComplementaryFilter(const ComplementaryConfig& cfg = {})
        : cfg_(cfg)
    {}

    const EstimatedState& update(const SensorBundle& s, double dt) override {

        // ── 1. Propagation IMU (toujours, 100 Hz) ────────────────────────
        if (s.imu.valid) {
            // Acceleration dans le repere inertiel :
            // L'IMU mesure ax dans le repere corps.
            // Simplification V1 : on suppose le pitch faible
            // -> ax_inertial ≈ imu.ax,  ay_inertial ≈ imu.ay - g
            const double ax_inertial = s.imu.ax;
            const double ay_inertial = s.imu.ay - gravity_;

            // Integration Euler des vitesses
            state_.vx += ax_inertial * dt;
            state_.vy += ay_inertial * dt;

            // Integration Euler des positions
            state_.x  += state_.vx * dt;
            state_.y  += state_.vy * dt;

            // Pitch depuis gyroscope (integration directe)
            state_.pitch += s.imu.omega * dt;
        }

        // ── 2. Correction GPS (10 Hz, quand disponible) ──────────────────
        if (s.gps.valid) {
            // Correction position par fusion complementaire
            state_.x += cfg_.alpha_pos * (s.gps.x - state_.x);
            state_.y += cfg_.alpha_pos * (s.gps.y - state_.y);

            // Estimation vitesse depuis diff GPS (approximation)
            if (prev_gps_valid_) {
                if (dt_since_gps_ < 1e-9) { prev_gps_x_ = s.gps.x; prev_gps_y_ = s.gps.y; prev_gps_valid_ = true; dt_since_gps_ = 0.0; return state_; }
                const double vx_gps = (s.gps.x - prev_gps_x_) / dt_since_gps_;
                const double vy_gps = (s.gps.y - prev_gps_y_) / dt_since_gps_;
                state_.vx += cfg_.alpha_vel * (vx_gps - state_.vx);
                state_.vy += cfg_.alpha_vel * (vy_gps - state_.vy);
            }

            prev_gps_x_     = s.gps.x;
            prev_gps_y_     = s.gps.y;
            prev_gps_valid_ = true;
            dt_since_gps_   = 0.0;
        } else {
            dt_since_gps_ += dt;
        }

        // ── 3. Correction Altimetre (50 Hz, quand disponible) ────────────
        if (s.alt.valid) {
            state_.y  += cfg_.alpha_alt * (s.alt.altitude - state_.y);
            // Correction douce sur vy depuis altimetre
            if (prev_alt_valid_) {
                if (dt_since_alt_ < 1e-9) { prev_alt_ = s.alt.altitude; prev_alt_valid_ = true; dt_since_alt_ = 0.0; return state_; }
                const double vy_alt = (s.alt.altitude - prev_alt_) / dt_since_alt_;
                state_.vy += cfg_.alpha_alt * (vy_alt - state_.vy);
            }
            prev_alt_       = s.alt.altitude;
            prev_alt_valid_ = true;
            dt_since_alt_   = 0.0;
        } else {
            dt_since_alt_ += dt;
        }

        // Contrainte sol
        if (state_.y < 0.0) {
            state_.y  = 0.0;
            state_.vy = 0.0;
        }

        return state_;
    }

    void reset() override {
        state_          = EstimatedState{};
        prev_gps_valid_ = false;
        prev_alt_valid_ = false;
        prev_gps_x_     = 0.0;
        prev_gps_y_     = 0.0;
        prev_alt_       = 0.0;
        dt_since_gps_   = 0.0;
        dt_since_alt_   = 0.0;
    }

    const char* getName() const override { return "ComplementaryFilter"; }

private:
    ComplementaryConfig cfg_;

    static constexpr double gravity_ = 9.81;

    bool   prev_gps_valid_ = false;
    double prev_gps_x_     = 0.0;
    double prev_gps_y_     = 0.0;
    double dt_since_gps_   = 0.0;

    bool   prev_alt_valid_ = false;
    double prev_alt_       = 0.0;
    double dt_since_alt_   = 0.0;
};

} // namespace estimation
} // namespace sil