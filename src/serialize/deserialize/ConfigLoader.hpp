#pragma once
#include <string>
#include <fstream>
#include <sstream>
#include <iostream>
#include <stdexcept>

namespace sil {
namespace core {

/**
 * @brief Parseur JSON minimal — sans dependance externe.
 *
 * Supporte uniquement les objets plats (pas d'imbrication) :
 *   {"key1": 1.5, "key2": true, "key3": "string"}
 *
 * Pas de nlohmann/json pour rester 100% portable Windows/Linux
 * sans gestionnaire de paquets.
 *
 * Usage :
 *   ConfigLoader cfg("config/aircraft.json");
 *   double mass = cfg.getDouble("mass", 2.0);
 *   int hz      = cfg.getInt("hz", 100);
 *   bool enable = cfg.getBool("enable_gust", false);
 */
class ConfigLoader {
public:
    explicit ConfigLoader(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) {
            std::cerr << "[ConfigLoader] Cannot open: " << path
                      << " -- using defaults\n";
            return;
        }
        std::ostringstream ss;
        ss << f.rdbuf();
        content_ = ss.str();
        valid_   = true;
    }

    bool isValid() const { return valid_; }

    double getDouble(const std::string& key, double def = 0.0) const {
        const std::string val = extractValue(key);
        if (val.empty()) return def;
        try { return std::stod(val); } catch (...) { return def; }
    }

    int getInt(const std::string& key, int def = 0) const {
        const std::string val = extractValue(key);
        if (val.empty()) return def;
        try { return std::stoi(val); } catch (...) { return def; }
    }

    bool getBool(const std::string& key, bool def = false) const {
        const std::string val = extractValue(key);
        if (val.empty()) return def;
        return (val == "true" || val == "1");
    }

    std::string getString(const std::string& key,
                          const std::string& def = "") const {
        const std::string val = extractValue(key);
        if (val.empty()) return def;
        // Enlever les guillemets si present
        if (val.size() >= 2 && val.front() == '"' && val.back() == '"')
            return val.substr(1, val.size() - 2);
        return val;
    }

private:
    std::string extractValue(const std::string& key) const {
        // Chercher "key" dans le contenu
        const std::string search = "\"" + key + "\"";
        size_t pos = content_.find(search);
        if (pos == std::string::npos) return "";

        // Trouver le ':' apres la cle
        size_t colon = content_.find(':', pos + search.size());
        if (colon == std::string::npos) return "";

        // Extraire la valeur (jusqu'a ',' ou '}')
        size_t start = colon + 1;
        while (start < content_.size() && std::isspace(content_[start]))
            ++start;

        size_t end = content_.find_first_of(",}", start);
        if (end == std::string::npos) end = content_.size();

        std::string val = content_.substr(start, end - start);
        // Trim
        while (!val.empty() && std::isspace(val.back()))  val.pop_back();
        while (!val.empty() && std::isspace(val.front())) val.erase(0, 1);
        return val;
    }

    std::string content_;
    bool        valid_ = false;
};

} // namespace core
} // namespace sil