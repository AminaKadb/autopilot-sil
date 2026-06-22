#pragma once
#include "../sensors/ISensor.hpp"
#include <vector>
#include <string>
#include <fstream>
#include <iterator>
#include <iostream>
#include <memory>

namespace sil {
namespace mission {

/**
 * @brief Scenario de panne : panne sur un capteur a un instant donne.
 */
struct FaultScenario {
    double      trigger_time_s;
    std::string sensor_name;
    sensors::FaultMode mode;
    double      duration_s;
};

/**
 * @brief Injecteur de pannes configurable via JSON ou code.
 *
 * Usage :
 *   FaultInjector fi;
 *   fi.addScenario({10.0, "GPS", FaultMode::SIGNAL_LOSS, 5.0});
 *   fi.update(t, gps, imu, alt);
 */
class FaultInjector {
public:
    FaultInjector() = default;

    void addScenario(const FaultScenario& s) {
        scenarios_.push_back(FaultScenarioInternal(s));
    }

    bool loadFromFile(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) {
            std::cerr << "[FaultInjector] Cannot open: " << path << "\n";
            return false;
        }

        // Lire tout le fichier
        std::string content;
        {
            std::string line;
            while (std::getline(f, line)) content += line + "\n";
        }

        size_t pos = 0;
        while (pos < content.size()) {
            size_t start = content.find('{', pos);
            if (start == std::string::npos) break;
            size_t end = content.find('}', start);
            if (end == std::string::npos) break;

            const std::string obj = content.substr(start + 1, end - start - 1);
            FaultScenario s;
            s.trigger_time_s = extractDouble(obj, "time",     0.0);
            s.duration_s     = extractDouble(obj, "duration", 0.0);
            s.sensor_name    = extractString(obj, "sensor",   "");
            s.mode           = parseFaultMode(extractString(obj, "mode", "NONE"));

            if (!s.sensor_name.empty())
                scenarios_.push_back(FaultScenarioInternal(s));

            pos = end + 1;
        }

        std::cout << "[FaultInjector] " << scenarios_.size()
                  << " scenarios charges depuis " << path << "\n";
        return true;
    }

    void update(double            t,
                sensors::ISensor& gps,
                sensors::ISensor& imu,
                sensors::ISensor& alt)
    {
        for (auto& s : scenarios_) {
            if (s.triggered_) {
                if (s.duration_s > 0.0 &&
                    t >= s.trigger_time_s + s.duration_s) {
                    appliFault(s.sensor_name, sensors::FaultMode::NONE,
                               gps, imu, alt);
                    s.expired_ = true;
                }
            } else if (!s.expired_ && t >= s.trigger_time_s) {
                std::cout << "[FaultInjector] t=" << t
                          << "s : " << faultModeStr(s.mode)
                          << " sur " << s.sensor_name << "\n";
                appliFault(s.sensor_name, s.mode, gps, imu, alt);
                s.triggered_ = true;
            }
        }
    }

    void reset() {
        for (auto& s : scenarios_) {
            s.triggered_ = false;
            s.expired_   = false;
        }
    }

    int scenarioCount() const {
        return static_cast<int>(scenarios_.size());
    }

private:
    struct FaultScenarioInternal : FaultScenario {
        FaultScenarioInternal() = default;
        explicit FaultScenarioInternal(const FaultScenario& s)
            : FaultScenario(s) {}
        bool triggered_ = false;
        bool expired_   = false;
    };
    std::vector<FaultScenarioInternal> scenarios_;

    void appliFault(const std::string& name, sensors::FaultMode mode,
                    sensors::ISensor& gps, sensors::ISensor& imu,
                    sensors::ISensor& alt)
    {
        if (name == "GPS")            gps.injectFault(mode);
        else if (name == "IMU")       imu.injectFault(mode);
        else if (name == "Altimeter") alt.injectFault(mode);
    }

    static sensors::FaultMode parseFaultMode(const std::string& s) {
        if (s == "SIGNAL_LOSS") return sensors::FaultMode::SIGNAL_LOSS;
        if (s == "FREEZE")      return sensors::FaultMode::FREEZE;
        if (s == "NOISE_SPIKE") return sensors::FaultMode::NOISE_SPIKE;
        if (s == "BIAS_DRIFT")  return sensors::FaultMode::BIAS_DRIFT;
        return sensors::FaultMode::NONE;
    }

    static const char* faultModeStr(sensors::FaultMode m) {
        switch (m) {
            case sensors::FaultMode::SIGNAL_LOSS: return "SIGNAL_LOSS";
            case sensors::FaultMode::FREEZE:      return "FREEZE";
            case sensors::FaultMode::NOISE_SPIKE: return "NOISE_SPIKE";
            case sensors::FaultMode::BIAS_DRIFT:  return "BIAS_DRIFT";
            default:                              return "NONE";
        }
    }

    static double extractDouble(const std::string& obj,
                                const std::string& key, double def) {
        const std::string search = "\"" + key + "\"";
        size_t p = obj.find(search);
        if (p == std::string::npos) return def;
        size_t c = obj.find(':', p);
        if (c == std::string::npos) return def;
        try { return std::stod(obj.substr(c + 1)); } catch (...) { return def; }
    }

    static std::string extractString(const std::string& obj,
                                     const std::string& key,
                                     const std::string& def) {
        const std::string search = "\"" + key + "\"";
        size_t p = obj.find(search);
        if (p == std::string::npos) return def;
        size_t c = obj.find(':', p);
        if (c == std::string::npos) return def;
        size_t q1 = obj.find('"', c + 1);
        if (q1 == std::string::npos) return def;
        size_t q2 = obj.find('"', q1 + 1);
        if (q2 == std::string::npos) return def;
        return obj.substr(q1 + 1, q2 - q1 - 1);
    }
};

} // namespace mission
} // namespace sil