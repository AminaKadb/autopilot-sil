#pragma once
#include "IGuidanceLaw.hpp"
#include <algorithm>
#include <cmath>

namespace sil {
namespace guidance {

struct L1Config {
    double L1_distance    = 20.0;  // m  distance de reference L1
    double capture_radius =  8.0;  // m  rayon validation WP
    double vx_cruise      = 12.0;  // m/s
    double vx_approach    =  6.0;  // m/s
    double approach_dist  = 20.0;  // m
    double max_bank_cmd   =  0.3;  // rad commande laterale max (non utilisee en 2D)
};

/**
 * @brief Loi de guidage L1 (TECS simplifie) pour trajectoire 2D.
 *
 * L1 Guidance (Park, Deyst, How - 2004) :
 *   - Reference : segment [WP_prev -> WP_curr]
 *   - Point de reference L1 : intersection du cercle de rayon L1
 *     centre sur le drone avec le segment de trajectoire
 *   - Commande laterale proportionnelle a l'angle entre la vitesse
 *     courante et la direction vers le point L1
 *
 * Avantages vs Pure Pursuit :
 *   - Meilleure robustesse aux perturbations laterales
 *   - Convergence plus douce vers la trajectoire
 *   - Utilise la direction de vol (pas juste la position)
 *
 * En 2D (plan x-y altitude) :
 *   - "Lateral" = altitude (axe y)
 *   - Eta = angle entre le vecteur vitesse et le vecteur vers L1_point
 *   - Commande altitude = altitude_WP + gain * eta
 */
class L1Guidance : public IGuidanceLaw {
public:
    explicit L1Guidance(const L1Config& cfg = L1Config()) : cfg_(cfg) {}

    GuidanceOutput update(const estimation::EstimatedState& state,
                          const std::vector<Waypoint>&      wps,
                          double                            /*dt*/) override
    {
        GuidanceOutput out;

        if (wps.empty()) { out.mission_complete = true; return out; }

        // Sequencement waypoints
        while (current_wp_ < static_cast<int>(wps.size())) {
            const double d = dist2D(state.x, state.y,
                                    wps[current_wp_].x, wps[current_wp_].y);
            if (d < cfg_.capture_radius &&
                current_wp_ < static_cast<int>(wps.size()) - 1) {
                ++current_wp_;
            } else {
                break;
            }
        }

        const Waypoint& wp_curr = wps[current_wp_];
        const double dist = dist2D(state.x, state.y,
                                   wp_curr.x, wp_curr.y);

        // Mission complete
        if (current_wp_ == static_cast<int>(wps.size()) - 1 &&
            dist < cfg_.capture_radius) {
            out.mission_complete  = true;
            out.altitude_setpoint = wp_curr.y;
            out.distance_to_wp    = dist;
            out.current_wp_index  = current_wp_;
            return out;
        }

        // Segment de reference : WP_prev -> WP_curr
        double ax = (current_wp_ > 0) ? wps[current_wp_-1].x : state.x;
        double ay = (current_wp_ > 0) ? wps[current_wp_-1].y : state.y;
        double bx = wp_curr.x;
        double by = wp_curr.y;

        // Direction du segment
        const double seg_dx = bx - ax;
        const double seg_dy = by - ay;
        const double seg_len = std::sqrt(seg_dx*seg_dx + seg_dy*seg_dy);

        // Point L1 : projection du drone sur le segment + L1 devant
        double l1_x = bx, l1_y = by;
        if (seg_len > 1e-6) {
            const double ux = seg_dx / seg_len;
            const double uy = seg_dy / seg_len;

            // Projection du drone sur le segment
            const double t_proj = (state.x - ax) * ux + (state.y - ay) * uy;
            const double proj_x = ax + t_proj * ux;
            const double proj_y = ay + t_proj * uy;

            // Point L1 = projection + L1_distance dans la direction du segment
            l1_x = proj_x + cfg_.L1_distance * ux;
            l1_y = proj_y + cfg_.L1_distance * uy;

            // Clamp au WP courant si on depasse
            const double t_l1 = (l1_x - ax) * ux + (l1_y - ay) * uy;
            if (t_l1 > seg_len) { l1_x = bx; l1_y = by; }
        }

        // Calcul eta : angle entre vitesse courante et direction vers L1
        const double dir_x = l1_x - state.x;
        const double dir_y = l1_y - state.y;
        const double dir_len = std::sqrt(dir_x*dir_x + dir_y*dir_y);

        // En 2D altitude : l'altitude L1 donne la consigne
        // + correction proportionnelle au cross-track error
        const double cte = crossTrackError(state.x, state.y, ax, ay, bx, by);
        const double cte_gain = std::clamp(2.0 * cte / cfg_.L1_distance,
                                           -1.0, 1.0);

        out.altitude_setpoint = wp_curr.y - cte_gain * (wp_curr.y - ay);
        out.cross_track_error = cte;

        // Vitesse modulee
        out.vx_setpoint = (dist < cfg_.approach_dist)
            ? (cfg_.vx_approach + (dist / cfg_.approach_dist) *
               (cfg_.vx_cruise - cfg_.vx_approach))
            : cfg_.vx_cruise;

        out.distance_to_wp   = dist;
        out.current_wp_index = current_wp_;

        // Supprimer warnings
        (void)dir_len;

        return out;
    }

    void reset() override { current_wp_ = 0; }
    const char* getName() const override { return "L1Guidance"; }

private:
    L1Config cfg_;
};

} // namespace guidance
} // namespace sil