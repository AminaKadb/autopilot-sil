#pragma once
#include <algorithm>

namespace sil {
namespace control {

/**
 * @brief Parametres d'un controleur PID.
 */
struct PIDConfig {
    double kp       = 1.0;    // gain proportionnel
    double ki       = 0.0;    // gain integral
    double kd       = 0.0;    // gain derivatif
    double out_min  = -1e9;   // saturation basse sortie
    double out_max  =  1e9;   // saturation haute sortie
    double int_min  = -1e9;   // saturation basse integrale (anti-windup)
    double int_max  =  1e9;   // saturation haute integrale (anti-windup)
};

/**
 * @brief Controleur PID discret avec anti-windup et saturation de sortie.
 *
 * Algorithme (forme standard) :
 *   e(t)   = consigne - mesure
 *   P      = Kp * e
 *   I     += Ki * e * dt        (borne dans [int_min, int_max])
 *   D      = Kd * (e - e_prev) / dt
 *   output = clamp(P + I + D, out_min, out_max)
 *
 * Anti-windup : saturation de l'integrale independante de la sortie.
 * Cela evite l'accumulation excessive quand l'actionneur est sature.
 *
 * Utilisable pour OuterLoop (position) et InnerLoop (attitude).
 */
class PIDController {
public:
    explicit PIDController(const PIDConfig& cfg = {}) : cfg_(cfg) {}

    /**
     * @brief Calcule la commande PID pour une erreur donnee.
     * @param error  Erreur courante (consigne - mesure)
     * @param dt     Pas de temps (s)
     * @return       Commande saturee
     */
    double update(double error, double dt) {
        if (dt < 1e-9) return last_output_;

        // Proportionnel
        const double P = cfg_.kp * error;

        // Integral avec anti-windup
        integral_ += cfg_.ki * error * dt;
        integral_  = std::clamp(integral_, cfg_.int_min, cfg_.int_max);

        // Derivatif (filtre sur l'erreur, pas sur la mesure)
        double D = 0.0;
        if (first_) {
            first_ = false;
        } else {
            D = cfg_.kd * (error - prev_error_) / dt;
        }
        prev_error_ = error;

        last_output_ = std::clamp(P + integral_ + D,
                                  cfg_.out_min, cfg_.out_max);
        return last_output_;
    }

    void reset() {
        integral_    = 0.0;
        prev_error_  = 0.0;
        last_output_ = 0.0;
        first_       = true;
    }

    // Accesseurs utiles pour le debug et les tests
    double getIntegral()    const { return integral_; }
    double getLastOutput()  const { return last_output_; }
    double getLastError()   const { return prev_error_; }
    const PIDConfig& getConfig() const { return cfg_; }

    void setConfig(const PIDConfig& cfg) { cfg_ = cfg; }

private:
    PIDConfig cfg_;
    double    integral_    = 0.0;
    double    prev_error_  = 0.0;
    double    last_output_ = 0.0;
    bool      first_       = true;
};

} // namespace control
} // namespace sil