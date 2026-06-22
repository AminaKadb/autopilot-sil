#pragma once
#include "../physics/IIntegrator.hpp"  // SIL_PI
#include "../physics/DynamicsModel.hpp"

namespace sil {
namespace sensors {

/**
 * @brief Modes de panne injectables sur n'importe quel capteur.
 * Activables via FaultInjector (couche mission).
 */
enum class FaultMode {
    NONE,         // fonctionnement nominal
    SIGNAL_LOSS,  // capteur muet — retourne derniere valeur connue
    FREEZE,       // valeur figee au moment de l'injection
    NOISE_SPIKE,  // bruit amplifie x10
    BIAS_DRIFT,   // biais qui augmente lineairement dans le temps
};

/**
 * @brief Interface abstraite pour tous les capteurs simulés.
 *
 * Principe fondamental SIL :
 *   - Le constructeur recoit un acces a DynamicsModel (etat reel)
 *   - measure() retourne une valeur BRUITEE — jamais l'etat reel brut
 *   - L'autopilote n'a acces qu'aux sorties de measure()
 */
class ISensor {
public:
    virtual ~ISensor() = default;

    /**
     * @brief Produit une mesure bruitee a partir de l'etat reel.
     * @param dt  Pas de temps depuis le dernier appel (s)
     * @return    true si une nouvelle mesure est disponible ce pas
     *            (gestion de la frequence propre au capteur)
     */
    virtual bool update(double dt) = 0;

    /**
     * @brief Injecte un mode de panne.
     * @param mode  Mode de panne a activer (NONE = retour nominal)
     */
    virtual void injectFault(FaultMode mode) = 0;

    /**
     * @brief Frequence nominale du capteur (Hz).
     */
    virtual double getHz() const = 0;

    /**
     * @brief Nom du capteur pour le logging.
     */
    virtual const char* getName() const = 0;

protected:
    FaultMode fault_mode_ = FaultMode::NONE;
};

} // namespace sensors
} // namespace sil