#pragma once
#include "../physics/IIntegrator.hpp"  // SIL_PI
#include <cmath>
#include <algorithm>

namespace sil {
namespace utils {

/**
 * @brief Normalise un angle dans [-pi, pi].
 */
inline double wrapAngle(double a) {
    while (a >  SIL_PI) a -= 2.0 * SIL_PI;
    while (a < -SIL_PI) a += 2.0 * SIL_PI;
    return a;
}

/**
 * @brief Conversion degres -> radians.
 */
inline double deg2rad(double deg) { return deg * SIL_PI / 180.0; }

/**
 * @brief Conversion radians -> degres.
 */
inline double rad2deg(double rad) { return rad * 180.0 / SIL_PI; }

/**
 * @brief Clamp d'une valeur dans [lo, hi].
 */
template<typename T>
inline T clamp(T val, T lo, T hi) {
    return std::max(lo, std::min(hi, val));
}

/**
 * @brief Distance euclidienne 2D.
 */
inline double dist2D(double x1, double y1, double x2, double y2) {
    const double dx = x2 - x1;
    const double dy = y2 - y1;
    return std::sqrt(dx*dx + dy*dy);
}

/**
 * @brief Filtre passe-bas premier ordre (discrete).
 *   y(t+dt) = y(t) + (x - y(t)) * dt / tau
 */
inline double lowpass(double y, double x, double dt, double tau) {
    if (tau < 1e-9) return x;
    return y + (x - y) * dt / tau;
}

/**
 * @brief Rampe lineaire bornee — limite la vitesse de variation.
 *   Utile pour eviter les sauts de consigne brutaux.
 */
inline double rateLimit(double prev, double target,
                        double max_rate, double dt) {
    const double delta = target - prev;
    const double max_delta = max_rate * dt;
    return prev + clamp(delta, -max_delta, max_delta);
}

/**
 * @brief Bruit gaussien (Box-Muller) — pour tests sans capteur simule.
 */
inline double gaussianNoise(double sigma) {
    // Box-Muller transform
    static bool   have_spare = false;
    static double spare;
    if (have_spare) { have_spare = false; return sigma * spare; }
    static unsigned int seed = 12345;
    seed = seed * 1664525u + 1013904223u;
    const double u = (seed & 0x7FFFFFFF) / static_cast<double>(0x7FFFFFFF);
    seed = seed * 1664525u + 1013904223u;
    const double v = (seed & 0x7FFFFFFF) / static_cast<double>(0x7FFFFFFF);
    const double mag = sigma * std::sqrt(-2.0 * std::log(u + 1e-15));
    spare     = mag * std::cos(2.0 * SIL_PI * v);
    have_spare = true;
    return       mag * std::sin(2.0 * SIL_PI * v);
}

} // namespace utils
} // namespace sil