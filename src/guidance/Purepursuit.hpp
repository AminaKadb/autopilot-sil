#pragma once
#include "IGuidanceLaw.hpp"
#include <algorithm>

namespace sil {
namespace guidance {

struct PurePursuitConfig {
    double lookahead_dist  = 15.0;  // m  distance de visee devant le drone
    double capture_radius  =  8.0;  // m  rayon pour valider un waypoint
    double vx_cruise       = 12.0;  // m/s vitesse horizontale de croisiere
    double vx_approach     =  6.0;  // m/s vitesse reduite en approche WP
    double approach_dist   = 20.0;  // m  distance sous laquelle on ralentit
};

/**
 * @brief Loi de guidage Pure Pursuit 2D.
 *
 * Principe :
 *   1. Identifier le waypoint courant
 *   2. Projeter un point de visee (lookahead) sur la trajectoire
 *   3. Calculer la consigne d'altitude = altitude du WP courant
 *   4. Modulation de vitesse en approche
 *
 * Le Pure Pursuit est geometrique et simple :
 *   - Pas d'integrale, pas d'historique
 *   - Stable et predictible
 *   - Bien adapte aux trajectoires lentes
 *
 * Sequencement des waypoints :
 *   Un WP est valide quand la distance au drone < capture_radius.
 *   On passe alors automatiquement au WP suivant.
 */
class PurePursuit : public IGuidanceLaw {
public:
    explicit PurePursuit(const PurePursuitConfig& cfg = PurePursuitConfig())
        : cfg_(cfg) {}

    GuidanceOutput update(const estimation::EstimatedState& state,
                          const std::vector<Waypoint>&      wps,
                          double                            /*dt*/) override
    {
        GuidanceOutput out;

        if (wps.empty()) {
            out.mission_complete = true;
            return out;
        }

        // Sequencement : avancer au WP suivant si assez proche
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

        const Waypoint& wp = wps[current_wp_];
        const double dist  = dist2D(state.x, state.y, wp.x, wp.y);

        // Mission complete
        if (current_wp_ == static_cast<int>(wps.size()) - 1 &&
            dist < cfg_.capture_radius) {
            out.mission_complete  = true;
            out.altitude_setpoint = wp.y;
            out.distance_to_wp    = dist;
            out.current_wp_index  = current_wp_;
            return out;
        }

        // Consigne altitude = altitude du WP courant
        out.altitude_setpoint = wp.y;

        // Vitesse : reduire en approche
        if (dist < cfg_.approach_dist) {
            const double t = dist / cfg_.approach_dist;  // 0..1
            out.vx_setpoint = cfg_.vx_approach +
                              t * (cfg_.vx_cruise - cfg_.vx_approach);
        } else {
            out.vx_setpoint = cfg_.vx_cruise;
        }

        // Cross-track error (utile pour le log)
        if (current_wp_ > 0) {
            out.cross_track_error = crossTrackError(
                state.x, state.y,
                wps[current_wp_ - 1].x, wps[current_wp_ - 1].y,
                wp.x, wp.y);
        }

        out.distance_to_wp   = dist;
        out.current_wp_index = current_wp_;
        return out;
    }

    void reset() override { current_wp_ = 0; }
    const char* getName() const override { return "PurePursuit"; }

    int getCurrentWP() const { return current_wp_; }

private:
    PurePursuitConfig cfg_;
};

} // namespace guidance
} // namespace sil