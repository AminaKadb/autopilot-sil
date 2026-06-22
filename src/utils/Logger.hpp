#pragma once
#include <fstream>
#include <string>
#include <sstream>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <vector>

namespace sil {
namespace utils {

/**
 * @brief Logger CSV timestamps pour replay et analyse post-mission.
 *
 * Chaque ligne contient :
 *   timestamp_us, colonne1, colonne2, ...
 *
 * Le timestamp est genere via std::chrono (compatible Windows/Linux).
 *
 * Usage :
 *   Logger log("flight_log.csv", {"t", "x", "y", "thrust"});
 *   log.write({t, s.x, s.y, cmd.thrust});
 *   log.flush();  // optionnel, fait automatiquement a la fermeture
 */
class Logger {
public:
    /**
     * @brief Ouvre le fichier CSV et ecrit l'en-tete.
     * @param path     Chemin du fichier
     * @param headers  Noms des colonnes (timestamp_us est ajoute automatiquement)
     */
    Logger(const std::string&              path,
           const std::vector<std::string>& headers)
        : start_us_(nowUs())
    {
        file_.open(path);
        if (!file_.is_open()) {
            std::cerr << "[Logger] Cannot open: " << path << "\n";
            return;
        }

        // En-tete : timestamp_us + colonnes utilisateur
        file_ << "timestamp_us";
        for (const auto& h : headers)
            file_ << "," << h;
        file_ << "\n";

        valid_ = true;
    }

    ~Logger() {
        if (file_.is_open()) {
            file_.flush();
            file_.close();
        }
    }

    /**
     * @brief Ecrit une ligne de donnees.
     * @param values  Valeurs dans le meme ordre que les headers
     */
    void write(const std::vector<double>& values) {
        if (!valid_) return;

        const int64_t ts = nowUs() - start_us_;
        file_ << ts;
        for (double v : values)
            file_ << "," << std::fixed << std::setprecision(6) << v;
        file_ << "\n";
        ++line_count_;

        // Auto-flush toutes les 1000 lignes pour eviter perte de donnees
        if (line_count_ % 1000 == 0)
            file_.flush();
    }

    void flush() { if (valid_) file_.flush(); }

    bool    isValid()    const { return valid_; }
    int64_t getLineCount() const { return line_count_; }

    /**
     * @brief Timestamp courant en microsecondes depuis l'epoch.
     */
    static int64_t nowUs() {
        using namespace std::chrono;
        return duration_cast<microseconds>(
            steady_clock::now().time_since_epoch()).count();
    }

private:
    std::ofstream file_;
    bool          valid_      = false;
    int64_t       start_us_   = 0;
    int64_t       line_count_ = 0;
};

/**
 * @brief Watchdog de paquets UDP — detecte les pertes via sequence_id.
 *
 * Usage :
 *   PacketWatchdog wd;
 *   wd.update(frame.sequence_id);
 *   std::cout << "Pertes : " << wd.getLossCount() << "\n";
 */
class PacketWatchdog {
public:
    void update(uint32_t seq_id) {
        if (first_) {
            first_       = false;
            last_seq_    = seq_id;
            return;
        }

        const uint32_t expected = last_seq_ + 1;
        if (seq_id != expected) {
            const uint32_t lost = seq_id - expected;
            loss_count_ += lost;
        }
        last_seq_    = seq_id;
        total_count_ += 1;
    }

    uint64_t getLossCount()  const { return loss_count_; }
    uint64_t getTotalCount() const { return total_count_; }
    double   getLossRate()   const {
        if (total_count_ == 0) return 0.0;
        return static_cast<double>(loss_count_) / total_count_;
    }

    void reset() {
        first_       = true;
        last_seq_    = 0;
        loss_count_  = 0;
        total_count_ = 0;
    }

private:
    bool     first_       = true;
    uint32_t last_seq_    = 0;
    uint64_t loss_count_  = 0;
    uint64_t total_count_ = 0;
};

} // namespace utils
} // namespace sil