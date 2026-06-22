#pragma once
#include "../sensors/GpsSensor.hpp"
#include "../sensors/ImuSensor.hpp"
#include "../sensors/Altimeter.hpp"

namespace sil {
namespace estimation {

/**
 * @brief Etat estime par le filtre — ce que l'autopilote utilise.
 *
 * Jamais l'etat reel de DynamicsModel — uniquement ce que le filtre
 * reconstruit a partir des mesures capteurs bruitees.
 */
struct EstimatedState {
    double x        = 0.0;   // m    position horizontale estimee
    double y        = 0.0;   // m    altitude estimee
    double vx       = 0.0;   // m/s  vitesse horizontale estimee
    double vy       = 0.0;   // m/s  vitesse verticale estimee
    double pitch    = 0.0;   // rad  angle de tangage estime
    double bias_ax  = 0.0;   // m/s2 biais accelerometre estime (EKF uniquement)
    double bias_ay  = 0.0;   // m/s2 biais accelerometre y estime (EKF uniquement)
};

/**
 * @brief Bundle de mesures capteurs pour un pas de temps.
 * Passe en entree a IEstimator::update().
 */
struct SensorBundle {
    const sensors::GpsMeasurement&       gps;
    const sensors::ImuMeasurement&       imu;
    const sensors::AltimeterMeasurement& alt;
};

/**
 * @brief Interface abstraite pour les filtres d'estimation d'etat.
 *
 * Permet de swapper ComplementaryFilter <-> EKF sans modifier
 * le reste du code (autopilote, test, etc.).
 */
class IEstimator {
public:
    virtual ~IEstimator() = default;

    /**
     * @brief Met a jour l'estimation a partir des mesures capteurs.
     * @param sensors  Bundle GPS + IMU + Altimetre
     * @param dt       Pas de temps (s)
     * @return         Etat estime mis a jour
     */
    virtual const EstimatedState& update(const SensorBundle& sensors,
                                         double              dt) = 0;

    /**
     * @brief Remet le filtre a zero (etat initial).
     */
    virtual void reset() = 0;

    /**
     * @brief Nom du filtre pour le logging.
     */
    virtual const char* getName() const = 0;

    const EstimatedState& getState() const { return state_; }

protected:
    EstimatedState state_;
};

} // namespace estimation
} // namespace sil