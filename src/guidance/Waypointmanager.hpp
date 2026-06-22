#pragma once
#include "IGuidanceLaw.hpp"
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <iostream>

namespace sil {
namespace guidance {

/**
 * @brief Gestionnaire de waypoints.
 *
 * Charge depuis un fichier JSON minimal (pas de dependance externe) :
 *   [{"x":0,"y":0},{"x":100,"y":20},{"x":300,"y":30}]
 *
 * Parser JSON fait main -- robuste aux espaces et retours a la ligne.
 * Pas de dependance sur nlohmann/json pour rester portable Windows.
 */
class WaypointManager {
public:
    /**
     * @brief Charge les waypoints depuis un fichier JSON.
     * @param path  Chemin vers mission.json
     * @return      true si le chargement reussit
     */
    bool loadFromFile(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) {
            std::cerr << "[WaypointManager] Impossible d'ouvrir : " << path << "\n";
            return false;
        }

        std::string content((std::istreambuf_iterator<char>(f)),
                             std::istreambuf_iterator<char>());
        return parseJson(content);
    }

    /**
     * @brief Definit les waypoints directement (pour les tests sans fichier).
     */
    void setWaypoints(const std::vector<Waypoint>& wps) {
        waypoints_ = wps;
        for (int i = 0; i < static_cast<int>(waypoints_.size()); ++i)
            waypoints_[i].index = i;
    }

    const std::vector<Waypoint>& getWaypoints() const { return waypoints_; }
    int size() const { return static_cast<int>(waypoints_.size()); }

    void print() const {
        std::cout << "[Mission] " << waypoints_.size() << " waypoints :\n";
        for (const auto& wp : waypoints_)
            std::cout << "  WP" << wp.index
                      << " : x=" << wp.x << "m  y=" << wp.y << "m\n";
    }

private:
    std::vector<Waypoint> waypoints_;

    /**
     * @brief Parseur JSON minimal pour tableau de {x, y}.
     * Supporte : [{"x":0,"y":0},{"x":100.5,"y":20}]
     */
    bool parseJson(const std::string& json) {
        waypoints_.clear();
        size_t pos = 0;
        int idx = 0;

        while (pos < json.size()) {
            // Chercher '{'
            size_t start = json.find('{', pos);
            if (start == std::string::npos) break;
            size_t end = json.find('}', start);
            if (end == std::string::npos) break;

            std::string obj = json.substr(start + 1, end - start - 1);
            Waypoint wp;
            wp.index = idx++;

            // Extraire x
            size_t xpos = obj.find("\"x\"");
            if (xpos == std::string::npos) xpos = obj.find("'x'");
            if (xpos != std::string::npos) {
                size_t colon = obj.find(':', xpos);
                if (colon != std::string::npos)
                    wp.x = std::stod(obj.substr(colon + 1));
            }

            // Extraire y
            size_t ypos = obj.find("\"y\"");
            if (ypos == std::string::npos) ypos = obj.find("'y'");
            if (ypos != std::string::npos) {
                size_t colon = obj.find(':', ypos);
                if (colon != std::string::npos)
                    wp.y = std::stod(obj.substr(colon + 1));
            }

            waypoints_.push_back(wp);
            pos = end + 1;
        }

        if (waypoints_.empty()) {
            std::cerr << "[WaypointManager] Aucun waypoint parse\n";
            return false;
        }
        return true;
    }
};

} // namespace guidance
} // namespace sil