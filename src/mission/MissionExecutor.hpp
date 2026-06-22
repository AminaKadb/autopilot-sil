#pragma once
#include "../guidance/WaypointManager.hpp"
#include "../guidance/IGuidanceLaw.hpp"
#include "FaultInjector.hpp"
#include <string>
#include <iostream>

namespace sil {
namespace mission {

/**
 * @brief Etat de la mission.
 */
enum class MissionState {
    IDLE,       // Mission non demarree
    TAKEOFF,    // Decollage open-loop
    ACTIVE,     // Guidage vers waypoints
    COMPLETE,   // Dernier waypoint atteint
    ABORTED,    // Mission interrompue (panne critique)
};

/**
 * @brief Configuration de la mission.
 */
struct MissionConfig {
    double takeoff_altitude    = 15.0;   // m  altitude cible decollage
    double takeoff_thrust      = 28.0;   // N
    double takeoff_elevator    = 0.018;  // rad
    double takeoff_pitch_limit = 0.262;  // rad (15 deg)
    double max_flight_time_s   = 300.0;  // s  timeout securite
};

/**
 * @brief Sequenceur de mission : gere les phases de vol et les pannes.
 *
 * Orchestre :
 *   1. Chargement mission.json (waypoints)
 *   2. Phase de decollage open-loop
 *   3. Activation du guidage (PurePursuit ou L1)
 *   4. Injection de pannes horodatees
 *   5. Detection fin de mission
 *
 * Usage dans plant_main.cpp :
 *   MissionExecutor exec;
 *   exec.loadMission("config/mission.json");
 *   exec.loadFaults("config/faults.json");
 *   exec.start();
 *
 *   while (running) {
 *       exec.update(t, state, gps, imu, alt);
 *       Command cmd = exec.getCommand();
 *       drone.step(cmd, env, DT);
 *   }
 */
class MissionExecutor {
public:
    explicit MissionExecutor(const MissionConfig& cfg = MissionConfig())
        : cfg_(cfg) {}

    bool loadMission(const std::string& path) {
        bool ok = wp_mgr_.loadFromFile(path);
        if (ok) {
            std::cout << "[Mission] Charge depuis " << path << "\n";
            wp_mgr_.print();
        }
        return ok;
    }

    bool loadFaults(const std::string& path) {
        return fault_injector_.loadFromFile(path);
    }

    void setWaypoints(const std::vector<guidance::Waypoint>& wps) {
        wp_mgr_.setWaypoints(wps);
    }

    void start() {
        state_   = MissionState::TAKEOFF;
        t_start_ = 0.0;
        std::cout << "[Mission] Demarrage\n";
    }

    void abort() {
        state_ = MissionState::ABORTED;
        std::cout << "[Mission] ABORT\n";
    }

    /**
     * @brief Met a jour le sequenceur.
     * @param t         Temps simulation (s)
     * @param drone_y   Altitude reelle du drone (m)
     * @param drone_pitch Pitch reel (rad)
     * @param go        Sortie du guidage (si disponible)
     * @param gps/imu/alt Capteurs pour injection de pannes
     * @return          Commande a appliquer aux actionneurs
     */
    physics::Command update(double t,
                            double drone_y,
                            double drone_pitch,
                            const guidance::GuidanceOutput& go,
                            sensors::ISensor& gps,
                            sensors::ISensor& imu,
                            sensors::ISensor& alt)
    {
        // Injection de pannes
        fault_injector_.update(t - t_start_, gps, imu, alt);

        // Timeout securite
        if (t - t_start_ > cfg_.max_flight_time_s && state_ == MissionState::ACTIVE)
            abort();

        physics::Command cmd;

        switch (state_) {
            case MissionState::TAKEOFF:
                cmd = doTakeoff(drone_y, drone_pitch);
                break;

            case MissionState::ACTIVE:
                if (go.mission_complete) {
                    state_ = MissionState::COMPLETE;
                    std::cout << "[Mission] COMPLETE a t=" << t << "s\n";
                }
                // Les commandes sont fournies par le controleur externe
                // Le MissionExecutor ne les genere pas en phase ACTIVE
                break;

            case MissionState::COMPLETE:
            case MissionState::ABORTED:
                cmd = { 0.0, 0.0 };   // moteur coupe
                break;

            default:
                break;
        }

        return cmd;
    }

    MissionState getState() const { return state_; }
    bool isTakeoffDone() const { return state_ != MissionState::TAKEOFF &&
                                        state_ != MissionState::IDLE; }
    bool isComplete()    const { return state_ == MissionState::COMPLETE; }
    bool isAborted()     const { return state_ == MissionState::ABORTED; }

    const std::vector<guidance::Waypoint>& getWaypoints() const {
        return wp_mgr_.getWaypoints();
    }

    const char* stateStr() const {
        switch (state_) {
            case MissionState::IDLE:     return "IDLE";
            case MissionState::TAKEOFF:  return "TAKEOFF";
            case MissionState::ACTIVE:   return "ACTIVE";
            case MissionState::COMPLETE: return "COMPLETE";
            case MissionState::ABORTED:  return "ABORTED";
        }
        return "UNKNOWN";
    }

private:
    physics::Command doTakeoff(double drone_y, double drone_pitch) {
        physics::Command cmd;

        if (drone_y < 0.5 && drone_pitch < 0.05) {
            // Phase A : acceleration
            cmd.thrust   = cfg_.takeoff_thrust;
            cmd.elevator = 0.0;
        } else if (drone_pitch < cfg_.takeoff_pitch_limit && drone_y < 1.0) {
            // Phase B : rotation nose-up
            cmd.thrust   = cfg_.takeoff_thrust;
            cmd.elevator = cfg_.takeoff_elevator;
        } else if (drone_y < cfg_.takeoff_altitude) {
            // Phase C : montee
            cmd.thrust   = cfg_.takeoff_thrust;
            cmd.elevator = std::clamp(-drone_pitch * 0.02, -0.01, 0.01);
        } else {
            // Decollage termine
            state_ = MissionState::ACTIVE;
            std::cout << "[Mission] Decollage complete -> ACTIVE\n";
            cmd.thrust   = 20.0;
            cmd.elevator = 0.0;
        }

        return cmd;
    }

    MissionConfig              cfg_;
    MissionState               state_   = MissionState::IDLE;
    double                     t_start_ = 0.0;
    guidance::WaypointManager  wp_mgr_;
    FaultInjector              fault_injector_;
};

} // namespace mission
} // namespace sil