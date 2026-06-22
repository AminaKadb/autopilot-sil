#pragma once
#include "../estimation/IEstimator.hpp"
#include "../physics/IIntegrator.hpp"
#include <cmath>
#include <vector>

namespace sil {
namespace guidance {

struct Waypoint {
    double x     = 0.0;
    double y     = 0.0;
    int    index = 0;
};

struct GuidanceOutput {
    double altitude_setpoint = 0.0;
    double vx_setpoint       = 0.0;
    double cross_track_error = 0.0;
    double distance_to_wp    = 0.0;
    int    current_wp_index  = 0;
    bool   mission_complete  = false;
};

class IGuidanceLaw {
public:
    virtual ~IGuidanceLaw() = default;

    virtual GuidanceOutput update(
        const estimation::EstimatedState& state,
        const std::vector<Waypoint>&      waypoints,
        double                            dt) = 0;

    virtual void reset() = 0;
    virtual const char* getName() const = 0;

protected:
    int current_wp_ = 0;

    static double dist2D(double x1, double y1, double x2, double y2) {
        const double dx = x2 - x1;
        const double dy = y2 - y1;
        return std::sqrt(dx*dx + dy*dy);
    }

    static double crossTrackError(double px, double py,
                                  double ax, double ay,
                                  double bx, double by)
    {
        const double abx = bx - ax, aby = by - ay;
        const double ab_len = std::sqrt(abx*abx + aby*aby);
        if (ab_len < 1e-6) return 0.0;
        const double apx = px - ax, apy = py - ay;
        return (apx * aby - apy * abx) / ab_len;
    }
};

} // namespace guidance
} // namespace sil