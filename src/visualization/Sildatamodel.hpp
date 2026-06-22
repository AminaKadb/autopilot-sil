#pragma once
#include <QObject>
#include <QVector>
#include <QPointF>
#include <QString>
#include <cstdint>

namespace sil {
namespace visualization {

/**
 * @brief Etat capteur avec qualite.
 */
struct SensorStatus {
    enum class State { OK, DEGRADED, FAILED };
    State   state  = State::OK;
    double  param  = 0.0;
    QString label;
    QString detail;

    SensorStatus() = default;
    SensorStatus(const QString& lbl, const QString& det,
                 State st, double p)
        : state(st), param(p), label(lbl), detail(det) {}
};

/**
 * @brief Waypoint pour affichage carte.
 */
struct WaypointViz {
    double  x = 0.0;
    double  y = 0.0;
    int     index = 0;
    bool    active = false;
    bool    done   = false;
};

/**
 * @brief Toutes les donnees necessaires a l'interface.
 * Mis a jour par UdpReceiver, lu par tous les widgets.
 */
class SilDataModel : public QObject {
    Q_OBJECT

public:
    explicit SilDataModel(QObject* parent = nullptr) : QObject(parent) {}

    // ── Telemetrie principale ───────────────────────────────────────────
    double x_true    = 0.0;
    double y_true    = 0.0;
    double vx_true   = 0.0;
    double vy_true   = 0.0;
    double pitch_deg = 0.0;
    double omega     = 0.0;

    // ── EKF ────────────────────────────────────────────────────────────
    double x_est     = 0.0;
    double y_est     = 0.0;
    double vx_est    = 0.0;
    double vy_est    = 0.0;
    double bias_ax   = 0.0;
    double cov_y     = 0.0;
    double err_pos   = 0.0;
    double err_vel   = 0.0;
    double innov_gps = 0.0;
    bool   ekf_converged = false;

    // ── Commandes ───────────────────────────────────────────────────────
    double thrust    = 0.0;
    double elevator  = 0.0;

    // ── Guidage ─────────────────────────────────────────────────────────
    int    wp_current    = 0;
    int    wp_total      = 5;
    double dist_to_wp    = 0.0;
    double cross_track   = 0.0;
    double heading_des   = 0.0;
    double heading_act   = 0.0;
    QString guidance_law = "PurePursuit";

    // ── Mission ─────────────────────────────────────────────────────────
    QString mission_state = "ACTIVE";
    QVector<WaypointViz> waypoints;

    // ── Capteurs ────────────────────────────────────────────────────────
    SensorStatus gps_status;
    SensorStatus imu_status;
    SensorStatus alt_status;

    // ── Fault injection ─────────────────────────────────────────────────
    QString fault_scenario = "None";
    double  fault_remaining = 0.0;

    // ── Environnement ───────────────────────────────────────────────────
    double wind_vx    = 0.0;
    double wind_vy    = 0.0;
    double gust_mag   = 0.0;
    double turb_std   = 0.0;

    // ── Performance systeme ─────────────────────────────────────────────
    double hz_plant     = 0.0;
    double hz_sensors   = 0.0;
    double hz_ekf       = 0.0;
    double hz_autopilot = 0.0;
    double hz_udp       = 0.0;
    double udp_latency_ms = 0.0;
    uint64_t pkt_lost   = 0;
    uint64_t pkt_total  = 0;

    // ── Temps ───────────────────────────────────────────────────────────
    double sim_time_s = 0.0;

    // ── Historiques pour graphes (ring buffers, 300 points = 3s a 100Hz)
    static constexpr int HISTORY = 300;
    QVector<double> hist_alt;
    QVector<double> hist_cte;
    QVector<double> hist_thrust;
    QVector<double> hist_elevator;
    QVector<double> hist_ekf_err;
    QVector<QPointF> traj_true;
    QVector<QPointF> traj_est;

    // ── Log systeme ─────────────────────────────────────────────────────
    QVector<QString> log_entries;
    static constexpr int MAX_LOG = 50;

    void addLog(const QString& level, const QString& msg) {
        QString entry = QString("[%1s] %2  %3")
            .arg(sim_time_s, 6, 'f', 1)
            .arg(level)
            .arg(msg);
        log_entries.prepend(entry);
        if (log_entries.size() > MAX_LOG)
            log_entries.removeLast();
    }

    void pushHistory(double alt, double cte, double thr, double elev, double ekf_e) {
        auto push = [](QVector<double>& v, double val, int max) {
            v.append(val);
            if (v.size() > max) v.removeFirst();
        };
        push(hist_alt,      alt,   HISTORY);
        push(hist_cte,      cte,   HISTORY);
        push(hist_thrust,   thr,   HISTORY);
        push(hist_elevator, elev,  HISTORY);
        push(hist_ekf_err,  ekf_e, HISTORY);
    }

signals:
    void dataUpdated();
};

} // namespace visualization
} // namespace sil