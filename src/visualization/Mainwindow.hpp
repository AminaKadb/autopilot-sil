#pragma once
#include <QMainWindow>
#include <QWidget>
#include <QLabel>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QFrame>
#include <QFont>
#include <QTimer>
#include <QPushButton>
#include <QTextEdit>
#include <QScrollBar>

#include "SilDataModel.hpp"
#include "MissionMapWidget.hpp"
#include "AttitudeWidget.hpp"

namespace sil {
namespace visualization {

// ── Widget mini-graphe ───────────────────────────────────────────────────────

class MiniPlot : public QWidget {
    Q_OBJECT
public:
    MiniPlot(const QString& title, const QColor& color,
             QWidget* parent = nullptr)
        : QWidget(parent), title_(title), color_(color)
    { setMinimumHeight(50); }

    void setData(const QVector<double>& data) { data_ = data; update(); }
    void setDark(bool d) { dark_ = d; update(); }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        const QColor bg = dark_ ? QColor(0x16,0x1b,0x22)
                                 : Qt::white;
        p.fillRect(rect(), bg);

        // Titre
        p.setFont(QFont("monospace", 7));
        p.setPen(dark_ ? QColor(0x7d,0x85,0x90)
                       : QColor(0x5f,0x5e,0x5a));
        p.drawText(4, 10, title_);

        if (data_.size() < 2) return;

        double vmin = *std::min_element(data_.begin(), data_.end());
        double vmax = *std::max_element(data_.begin(), data_.end());
        if (std::abs(vmax - vmin) < 0.01) { vmax += 1; vmin -= 1; }

        const int W = width(), H = height() - 14;
        const int N = data_.size();

        // Ligne zero
        if (vmin < 0 && vmax > 0) {
            const int zy = 14 + H - static_cast<int>(
                (-vmin) / (vmax - vmin) * H);
            p.setPen(QPen(dark_ ? QColor(0x21,0x26,0x2d)
                                : QColor(0xe8,0xe6,0xdf), 0.5));
            p.drawLine(0, zy, W, zy);
        }

        // Courbe
        p.setPen(QPen(color_, 1.5));
        QPolygonF poly;
        for (int i = 0; i < N; ++i) {
            const double fx = static_cast<double>(i) / (N-1) * W;
            const double fy = 14 + H - (data_[i] - vmin)
                              / (vmax - vmin) * H;
            poly << QPointF(fx, fy);
        }
        p.drawPolyline(poly);
    }

private:
    QString         title_;
    QColor          color_;
    QVector<double> data_;
    bool            dark_ = true;
};

// ── Helpers factory ──────────────────────────────────────────────────────────

static QLabel* makeLabel(const QString& text, int size = 10,
                         bool bold = false)
{
    auto* l = new QLabel(text);
    QFont f("monospace", size);
    f.setBold(bold);
    l->setFont(f);
    return l;
}

static QFrame* makeSeparator(bool horizontal = true) {
    auto* f = new QFrame;
    f->setFrameShape(horizontal ? QFrame::HLine : QFrame::VLine);
    f->setFrameShadow(QFrame::Plain);
    return f;
}

// ── MainWindow ───────────────────────────────────────────────────────────────

class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(SilDataModel* model, QWidget* parent = nullptr)
        : QMainWindow(parent), model_(model)
    {
        setWindowTitle("Autopilot SIL — Ground Control Station v1.0");
        resize(1400, 900);

        buildUI();
        applyTheme(dark_);

        // Refresh UI a 25 Hz
        refresh_timer_ = new QTimer(this);
        connect(refresh_timer_, &QTimer::timeout,
                this,           &MainWindow::refreshUI);
        refresh_timer_->start(40);

        connect(model_, &SilDataModel::dataUpdated,
                this,   &MainWindow::refreshUI);
    }

private slots:
    void refreshUI() {
        updateKpiBar();
        updateNavPanel();
        updateSensorsPanel();
        updateEkfPanel();
        updateEnvPanel();
        updatePerfPanel();
        updateMissionTimeline();
        updateCharts();
        updateLog();

        map_widget_->update();
        attitude_widget_->update();
    }

    void toggleTheme() {
        dark_ = !dark_;
        applyTheme(dark_);
        theme_btn_->setText(dark_ ? "Light" : "Dark");
    }

private:
    // ── Construction UI ──────────────────────────────────────────────────

    void buildUI() {
        auto* central = new QWidget;
        setCentralWidget(central);
        auto* root = new QVBoxLayout(central);
        root->setSpacing(5);
        root->setContentsMargins(8, 8, 8, 8);

        // Header
        root->addLayout(buildHeader());
        root->addLayout(buildKpiBar());
        root->addLayout(buildMainArea(), 3);
        root->addLayout(buildCharts());
        root->addWidget(buildLogPanel());
    }

    QHBoxLayout* buildHeader() {
        auto* lay = new QHBoxLayout;

        auto* title = makeLabel("Autopilot SIL — GCS v1.0", 11, true);
        lay->addWidget(title);

        status_badge_ = makeLabel("● ACTIVE", 9);
        lay->addWidget(status_badge_);

        fault_badge_ = makeLabel("", 9);
        lay->addWidget(fault_badge_);

        lay->addStretch();

        clock_label_ = makeLabel("t = 0.0 s · UDP :9999 · 100 Hz", 9);
        lay->addWidget(clock_label_);

        theme_btn_ = new QPushButton("Light");
        theme_btn_->setFont(QFont("monospace", 8));
        theme_btn_->setFixedSize(60, 22);
        connect(theme_btn_, &QPushButton::clicked,
                this,        &MainWindow::toggleTheme);
        lay->addWidget(theme_btn_);

        return lay;
    }

    QHBoxLayout* buildKpiBar() {
        auto* lay = new QHBoxLayout;
        lay->setSpacing(5);

        auto addKpi = [&](const QString& lbl, QLabel*& val) {
            auto* frame = new QFrame;
            frame->setFrameShape(QFrame::StyledPanel);
            frame->setFixedHeight(52);
            auto* v = new QVBoxLayout(frame);
            v->setSpacing(1);
            v->setContentsMargins(8, 4, 8, 4);
            val = makeLabel("--", 15, true);
            val->setAlignment(Qt::AlignCenter);
            auto* l = makeLabel(lbl, 8);
            l->setAlignment(Qt::AlignCenter);
            v->addWidget(val);
            v->addWidget(l);
            lay->addWidget(frame, 1);
            kpi_frames_.append(frame);
        };

        addKpi("Altitude (m)", kpi_alt_);
        addKpi("Vx (m/s)",     kpi_vx_);
        addKpi("Vy (m/s)",     kpi_vy_);
        addKpi("Pitch (°)",    kpi_pitch_);
        addKpi("Thrust (N)",   kpi_thrust_);
        addKpi("Waypoint",     kpi_wp_);
        addKpi("Pkt lost",     kpi_pkt_);

        return lay;
    }

    QHBoxLayout* buildMainArea() {
        auto* lay = new QHBoxLayout;
        lay->setSpacing(5);

        // ── Gauche : carte + attitude ────────────────────────────────────
        auto* left = new QVBoxLayout;

        map_widget_ = new MissionMapWidget(model_);
        map_widget_->setSizePolicy(QSizePolicy::Expanding,
                                   QSizePolicy::Expanding);
        left->addWidget(map_widget_, 3);

        attitude_widget_ = new AttitudeWidget(model_);
        attitude_widget_->setFixedHeight(110);
        left->addWidget(attitude_widget_);

        lay->addLayout(left, 2);

        // ── Milieu : Navigation + Mission timeline ───────────────────────
        auto* mid = new QVBoxLayout;
        mid->setSpacing(5);

        mid->addWidget(buildNavPanel());
        mid->addWidget(buildMissionTimeline());

        lay->addLayout(mid, 1);

        // ── Droite : Sensors + EKF + Env + Perf ─────────────────────────
        auto* right = new QVBoxLayout;
        right->setSpacing(5);

        right->addWidget(buildSensorsPanel());
        right->addWidget(buildEkfPanel());
        right->addWidget(buildEnvPanel());
        right->addWidget(buildPerfPanel());

        lay->addLayout(right, 1);

        return lay;
    }

    QFrame* buildNavPanel() {
        auto* f = makePanel("Navigation");
        auto* g = new QGridLayout;
        g->setSpacing(3);
        g->setContentsMargins(0, 0, 0, 0);

        addPanelRow(g, 0, "WP actif",        nav_wp_);
        addPanelRow(g, 1, "Distance",        nav_dist_);
        addPanelRow(g, 2, "Cross-track err", nav_cte_);
        addPanelRow(g, 3, "Heading désiré",  nav_hdg_des_);
        addPanelRow(g, 4, "Heading actuel",  nav_hdg_act_);
        addPanelRow(g, 5, "Loi guidage",     nav_law_);

        static_cast<QVBoxLayout*>(f->layout())->addLayout(g);
        nav_panel_ = f;
        return f;
    }

    QFrame* buildMissionTimeline() {
        auto* f = makePanel("Mission status");
        mission_timeline_layout_ = new QVBoxLayout;
        mission_timeline_layout_->setSpacing(2);
        static_cast<QVBoxLayout*>(f->layout())
            ->addLayout(mission_timeline_layout_);
        mission_panel_ = f;
        return f;
    }

    QFrame* buildSensorsPanel() {
        auto* f = makePanel("Sensors health");
        auto* g = new QGridLayout;
        g->setSpacing(3);
        g->setContentsMargins(0, 0, 0, 0);

        // GPS
        g->addWidget(makeLabel("GPS", 9), 0, 0);
        sensor_gps_badge_ = makeLabel("OK", 8);
        g->addWidget(sensor_gps_badge_, 0, 1, Qt::AlignRight);
        sensor_gps_detail_ = makeLabel("", 7);
        g->addWidget(sensor_gps_detail_, 1, 0, 1, 2, Qt::AlignRight);

        g->addWidget(makeSeparator(), 2, 0, 1, 2);

        // IMU
        g->addWidget(makeLabel("IMU", 9), 3, 0);
        sensor_imu_badge_ = makeLabel("OK", 8);
        g->addWidget(sensor_imu_badge_, 3, 1, Qt::AlignRight);
        sensor_imu_detail_ = makeLabel("", 7);
        g->addWidget(sensor_imu_detail_, 4, 0, 1, 2, Qt::AlignRight);

        g->addWidget(makeSeparator(), 5, 0, 1, 2);

        // Altimeter
        g->addWidget(makeLabel("Altimeter", 9), 6, 0);
        sensor_alt_badge_ = makeLabel("OK", 8);
        g->addWidget(sensor_alt_badge_, 6, 1, Qt::AlignRight);
        sensor_alt_detail_ = makeLabel("", 7);
        g->addWidget(sensor_alt_detail_, 7, 0, 1, 2, Qt::AlignRight);

        g->addWidget(makeSeparator(), 8, 0, 1, 2);

        // Fault injection
        g->addWidget(makeLabel("Fault injection", 8, true), 9, 0, 1, 2);
        addPanelRow(g, 10, "Scenario",   fault_scenario_lbl_);
        addPanelRow(g, 11, "Restant",    fault_remain_lbl_);

        static_cast<QVBoxLayout*>(f->layout())->addLayout(g);
        sensors_panel_ = f;
        return f;
    }

    QFrame* buildEkfPanel() {
        auto* f = makePanel("State estimation (EKF)");
        auto* g = new QGridLayout;
        g->setSpacing(3);
        g->setContentsMargins(0, 0, 0, 0);

        addPanelRow(g, 0, "Err. position", ekf_err_pos_);
        addPanelRow(g, 1, "Err. vitesse",  ekf_err_vel_);
        addPanelRow(g, 2, "Innovation GPS",ekf_innov_);
        addPanelRow(g, 3, "Biais ax",      ekf_bias_);
        addPanelRow(g, 4, "Cov diag [y]",  ekf_cov_);
        addPanelRow(g, 5, "Statut EKF",    ekf_status_);

        static_cast<QVBoxLayout*>(f->layout())->addLayout(g);
        ekf_panel_ = f;
        return f;
    }

    QFrame* buildEnvPanel() {
        auto* f = makePanel("Environment");
        auto* g = new QGridLayout;
        g->setSpacing(3);
        g->setContentsMargins(0, 0, 0, 0);

        addPanelRow(g, 0, "Vent",       env_wind_);
        addPanelRow(g, 1, "Rafale",     env_gust_);
        addPanelRow(g, 2, "Turbul. σ",  env_turb_);

        static_cast<QVBoxLayout*>(f->layout())->addLayout(g);
        env_panel_ = f;
        return f;
    }

    QFrame* buildPerfPanel() {
        auto* f = makePanel("System performance");
        auto* g = new QGridLayout;
        g->setSpacing(3);
        g->setContentsMargins(0, 0, 0, 0);

        addPanelRow(g, 0, "Plant",        perf_plant_);
        addPanelRow(g, 1, "EKF",          perf_ekf_);
        addPanelRow(g, 2, "UDP rx",       perf_udp_);
        addPanelRow(g, 3, "Latence UDP",  perf_lat_);
        addPanelRow(g, 4, "Pkt perdus",   perf_pkt_);

        static_cast<QVBoxLayout*>(f->layout())->addLayout(g);
        perf_panel_ = f;
        return f;
    }

    QHBoxLayout* buildCharts() {
        auto* lay = new QHBoxLayout;
        lay->setSpacing(5);

        chart_alt_   = new MiniPlot("Altitude (m)",     QColor(0x58,0xa6,0xff));
        chart_cte_   = new MiniPlot("Cross-track (m)",  QColor(0xd2,0x99,0x22));
        chart_thr_   = new MiniPlot("Thrust (N)",       QColor(0x3f,0xb9,0x50));
        chart_elev_  = new MiniPlot("Elevator (rad)",   QColor(0xd8,0x5a,0x30));

        lay->addWidget(chart_alt_);
        lay->addWidget(chart_cte_);
        lay->addWidget(chart_thr_);
        lay->addWidget(chart_elev_);

        return lay;
    }

    QFrame* buildLogPanel() {
        auto* f = makePanel("System log");
        f->setFixedHeight(72);
        log_text_ = new QTextEdit;
        log_text_->setReadOnly(true);
        log_text_->setFont(QFont("monospace", 8));
        log_text_->setFrameShape(QFrame::NoFrame);
        static_cast<QVBoxLayout*>(f->layout())->addWidget(log_text_);
        log_panel_ = f;
        return f;
    }

    // ── Helpers UI ───────────────────────────────────────────────────────

    QFrame* makePanel(const QString& title) {
        auto* f = new QFrame;
        f->setFrameShape(QFrame::StyledPanel);
        auto* lay = new QVBoxLayout(f);
        lay->setSpacing(4);
        lay->setContentsMargins(8, 6, 8, 6);
        auto* t = makeLabel(title.toUpper(), 8);
        lay->addWidget(t);
        panel_titles_.append(t);
        all_panels_.append(f);
        return f;
    }

    void addPanelRow(QGridLayout* g, int row,
                     const QString& label, QLabel*& val)
    {
        auto* l = makeLabel(label, 9);
        g->addWidget(l, row, 0);
        val = makeLabel("--", 9, true);
        val->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        g->addWidget(val, row, 1);
        row_labels_.append(l);
    }

    // ── Update slots ─────────────────────────────────────────────────────

    void updateKpiBar() {
        kpi_alt_  ->setText(QString::number(model_->y_true, 'f', 1));
        kpi_vx_   ->setText(QString::number(model_->vx_true,'f', 1));
        kpi_vy_   ->setText(QString::number(model_->vy_true,'f', 1));
        double p = model_->pitch_deg;
        while (p >  180.0) p -= 360.0;
        while (p < -180.0) p += 360.0;
        kpi_pitch_->setText(QString::number(p,'f', 1) + "°");
        kpi_thrust_->setText(QString::number(model_->thrust, 'f', 1));
        kpi_wp_   ->setText(QString("WP %1/%2")
            .arg(model_->wp_current).arg(model_->wp_total));
        kpi_pkt_  ->setText(QString::number(model_->pkt_lost));

        clock_label_->setText(
            QString("t = %1 s · UDP :9999 · %2 Hz")
            .arg(model_->sim_time_s, 0, 'f', 1)
            .arg(static_cast<int>(model_->hz_udp)));

        status_badge_->setText(
            QString("● %1").arg(model_->mission_state));

        if (!model_->fault_scenario.isEmpty() &&
            model_->fault_scenario != "None") {
            fault_badge_->setText(
                QString("⚠ %1").arg(model_->fault_scenario));
            fault_badge_->setVisible(true);
        } else {
            fault_badge_->setVisible(false);
        }
    }

    void updateNavPanel() {
        nav_wp_->setText(QString("WP %1 / %2")
            .arg(model_->wp_current).arg(model_->wp_total));
        nav_dist_->setText(
            QString("%1 m").arg(model_->dist_to_wp, 0,'f',1));
        nav_cte_->setText(
            QString("%1 m").arg(model_->cross_track, 0,'f',2));
        nav_hdg_des_->setText(
            QString("%1°").arg(model_->heading_des, 0,'f',0));
        nav_hdg_act_->setText(
            QString("%1°").arg(model_->heading_act, 0,'f',0));
        nav_law_->setText(model_->guidance_law);

        // CTE en orange si > 2m
        const QColor cte_col = std::abs(model_->cross_track) > 2.0
            ? QColor(0xd2,0x99,0x22) : (dark_ ? Qt::white : Qt::black);
        nav_cte_->setStyleSheet(
            QString("color: %1").arg(cte_col.name()));
    }

    void updateSensorsPanel() {
        auto setBadge = [&](QLabel* badge, QLabel* detail,
                            const SensorStatus& s) {
            switch (s.state) {
                case SensorStatus::State::OK:
                    badge->setText("OK");
                    badge->setStyleSheet(
                        "color:#3fb950;background:#0d2b1f;"
                        "padding:1px 5px;border-radius:3px;");
                    break;
                case SensorStatus::State::DEGRADED:
                    badge->setText("DRIFT");
                    badge->setStyleSheet(
                        "color:#d29922;background:#2d1e00;"
                        "padding:1px 5px;border-radius:3px;");
                    break;
                case SensorStatus::State::FAILED:
                    badge->setText("FAILED");
                    badge->setStyleSheet(
                        "color:#f85149;background:#2d0f0f;"
                        "padding:1px 5px;border-radius:3px;");
                    break;
            }
            detail->setText(s.detail);
            detail->setStyleSheet(
                dark_ ? "color:#7d8590" : "color:#5f5e5a");
        };

        setBadge(sensor_gps_badge_, sensor_gps_detail_, model_->gps_status);
        setBadge(sensor_imu_badge_, sensor_imu_detail_, model_->imu_status);
        setBadge(sensor_alt_badge_, sensor_alt_detail_, model_->alt_status);

        fault_scenario_lbl_->setText(
            model_->fault_scenario.isEmpty() ? "None" : model_->fault_scenario);
        fault_remain_lbl_->setText(
            model_->fault_remaining > 0
            ? QString("%1 s").arg(model_->fault_remaining, 0,'f',1)
            : "--");
    }

    void updateEkfPanel() {
        ekf_err_pos_->setText(
            QString("%1 m").arg(model_->err_pos, 0,'f',2));
        ekf_err_vel_->setText(
            QString("%1 m/s").arg(model_->err_vel, 0,'f',2));
        ekf_innov_->setText(
            QString("%1 m").arg(model_->innov_gps, 0,'f',2));
        ekf_bias_->setText(
            QString("%1 m/s²").arg(model_->bias_ax, 0,'f',3));
        ekf_cov_->setText(
            QString("%1").arg(model_->cov_y, 0,'f',4));
        ekf_status_->setText(
            model_->ekf_converged ? "CONVERGED" : "DIVERGING");
        ekf_status_->setStyleSheet(
            model_->ekf_converged
            ? "color:#3fb950;background:#0d2b1f;"
              "padding:1px 5px;border-radius:3px;"
            : "color:#f85149;background:#2d0f0f;"
              "padding:1px 5px;border-radius:3px;");
    }

    void updateEnvPanel() {
        env_wind_->setText(QString("%1 m/s")
            .arg(std::sqrt(model_->wind_vx * model_->wind_vx +
                           model_->wind_vy * model_->wind_vy), 0,'f',1));
        env_gust_->setText(
            QString("%1 m/s").arg(model_->gust_mag, 0,'f',1));
        env_turb_->setText(
            QString("%1 m/s").arg(model_->turb_std, 0,'f',2));
    }

    void updatePerfPanel() {
        perf_plant_->setText(
            QString("%1 Hz").arg(model_->hz_plant, 0,'f',1));
        perf_ekf_->setText(
            QString("%1 Hz").arg(model_->hz_ekf, 0,'f',1));
        perf_udp_->setText(
            QString("%1 Hz").arg(model_->hz_udp, 0,'f',1));
        perf_lat_->setText(
            QString("%1 ms").arg(model_->udp_latency_ms, 0,'f',1));
        perf_pkt_->setText(
            QString("%1 / %2")
            .arg(model_->pkt_lost)
            .arg(model_->pkt_total));
        perf_pkt_->setStyleSheet(
            model_->pkt_lost > 0 ? "color:#d29922" : "color:#3fb950");
    }

    void updateMissionTimeline() {
        // Nettoyer et reconstruire
        QLayoutItem* item;
        while ((item = mission_timeline_layout_->takeAt(0)) != nullptr) {
            delete item->widget();
            delete item;
        }

        struct Phase { QString name; int wp; };
        QVector<Phase> phases = {
            {"TAKEOFF", -1},
            {"WP1", 1}, {"WP2", 2}, {"WP3", 3},
            {"WP4", 4}
        };

        for (const auto& ph : phases) {
            auto* row = new QWidget;
            auto* lay = new QHBoxLayout(row);
            lay->setContentsMargins(0, 0, 0, 0);
            lay->setSpacing(6);

            const bool done   = (ph.wp  < model_->wp_current ||
                                  (ph.wp == -1 && model_->wp_current > 0));
            const bool active = (ph.wp == model_->wp_current);

            if (active) {
                row->setStyleSheet(
                    "background:#0d2b1f;border-radius:3px;"
                    "border-left:2px solid #3fb950;");
            }

            auto* icon = makeLabel(done ? "✓" : (active ? "►" : "□"), 9);
            icon->setStyleSheet(
                done   ? "color:#3fb950" :
                active ? "color:#3fb950" :
                         "color:#484f58");
            lay->addWidget(icon);

            auto* lbl = makeLabel(ph.name, 9);
            lbl->setStyleSheet(
                done   ? "color:#7d8590;text-decoration:line-through;" :
                active ? "color:#3fb950;font-weight:bold;" :
                         "color:#484f58;");
            lay->addWidget(lbl);

            if (active) {
                auto* dist = makeLabel(
                    QString("%1 m").arg(model_->dist_to_wp, 0,'f',0), 8);
                dist->setStyleSheet("color:#3fb950");
                dist->setAlignment(Qt::AlignRight);
                lay->addWidget(dist, 1);
            } else {
                lay->addStretch();
            }

            mission_timeline_layout_->addWidget(row);
        }
        mission_timeline_layout_->addStretch();
    }

    void updateCharts() {
        chart_alt_ ->setData(model_->hist_alt);
        chart_cte_ ->setData(model_->hist_cte);
        chart_thr_ ->setData(model_->hist_thrust);
        chart_elev_->setData(model_->hist_elevator);
    }

    void updateLog() {
        if (model_->log_entries.isEmpty()) return;
        QString html;
        for (const auto& e : model_->log_entries) {
            QString colored = e.toHtmlEscaped();
            if (e.contains("WARN"))
                colored = colored.replace("WARN",
                    "<span style='color:#d29922'>WARN</span>");
            else if (e.contains("ERR"))
                colored = colored.replace("ERR",
                    "<span style='color:#f85149'>ERR </span>");
            else
                colored = colored.replace("INFO",
                    "<span style='color:#3fb950'>INFO</span>");
            html += colored + "<br>";
        }
        log_text_->setHtml(html);
    }

    // ── Theme ─────────────────────────────────────────────────────────────

    void applyTheme(bool dark) {
        dark_ = dark;
        const QString bg   = dark ? "#0d1117" : "#f1efe8";
        const QString surf = dark ? "#161b22" : "#ffffff";
        const QString bord = dark ? "#30363d" : "#d3d1c7";
        const QString txt  = dark ? "#e6edf3" : "#2c2c2a";
        const QString muted= dark ? "#7d8590" : "#5f5e5a";

        setStyleSheet(QString(
            "QMainWindow, QWidget { background: %1; color: %2; }"
            "QFrame[frameShape='5'], QFrame[frameShape='4'] {"
            "  background: %3; border: 0.5px solid %4; border-radius: 6px; }"
            "QTextEdit { background: %3; color: %2; border: none; }"
            "QPushButton { background: %3; color: %2; border: 0.5px solid %4;"
            "  border-radius: 3px; padding: 2px 6px; }"
            "QPushButton:hover { background: %4; }"
        ).arg(bg, txt, surf, bord));

        for (auto* t : panel_titles_)
            t->setStyleSheet(
                QString("color:%1;font-size:8px;letter-spacing:0.07em;")
                .arg(muted));

        for (auto* l : row_labels_)
            l->setStyleSheet(QString("color:%1;").arg(muted));

        map_widget_    ->setDarkTheme(dark);
        attitude_widget_->setDarkTheme(dark);

        for (auto* c : {chart_alt_, chart_cte_, chart_thr_, chart_elev_})
            c->setDark(dark);

        log_text_->setStyleSheet(
            QString("background:%1;color:%2;").arg(surf, muted));
    }

    // ── Membres ───────────────────────────────────────────────────────────

    SilDataModel*    model_;
    QTimer*          refresh_timer_ = nullptr;
    bool             dark_          = true;

    // Header
    QLabel*     status_badge_  = nullptr;
    QLabel*     fault_badge_   = nullptr;
    QLabel*     clock_label_   = nullptr;
    QPushButton* theme_btn_    = nullptr;

    // KPI bar
    QLabel* kpi_alt_ = nullptr, *kpi_vx_ = nullptr, *kpi_vy_ = nullptr;
    QLabel* kpi_pitch_ = nullptr, *kpi_thrust_ = nullptr;
    QLabel* kpi_wp_ = nullptr, *kpi_pkt_ = nullptr;
    QVector<QFrame*> kpi_frames_;

    // Carte + attitude
    MissionMapWidget* map_widget_      = nullptr;
    AttitudeWidget*   attitude_widget_ = nullptr;

    // Navigation
    QFrame* nav_panel_ = nullptr;
    QLabel* nav_wp_ = nullptr, *nav_dist_ = nullptr;
    QLabel* nav_cte_ = nullptr, *nav_hdg_des_ = nullptr;
    QLabel* nav_hdg_act_ = nullptr, *nav_law_ = nullptr;

    // Mission timeline
    QFrame*      mission_panel_           = nullptr;
    QVBoxLayout* mission_timeline_layout_ = nullptr;

    // Sensors
    QFrame* sensors_panel_       = nullptr;
    QLabel* sensor_gps_badge_    = nullptr;
    QLabel* sensor_gps_detail_   = nullptr;
    QLabel* sensor_imu_badge_    = nullptr;
    QLabel* sensor_imu_detail_   = nullptr;
    QLabel* sensor_alt_badge_    = nullptr;
    QLabel* sensor_alt_detail_   = nullptr;
    QLabel* fault_scenario_lbl_  = nullptr;
    QLabel* fault_remain_lbl_    = nullptr;

    // EKF
    QFrame* ekf_panel_ = nullptr;
    QLabel* ekf_err_pos_ = nullptr, *ekf_err_vel_ = nullptr;
    QLabel* ekf_innov_ = nullptr, *ekf_bias_ = nullptr;
    QLabel* ekf_cov_ = nullptr, *ekf_status_ = nullptr;

    // Env
    QFrame* env_panel_ = nullptr;
    QLabel* env_wind_ = nullptr, *env_gust_ = nullptr, *env_turb_ = nullptr;

    // Perf
    QFrame* perf_panel_ = nullptr;
    QLabel* perf_plant_ = nullptr, *perf_ekf_ = nullptr;
    QLabel* perf_udp_ = nullptr, *perf_lat_ = nullptr, *perf_pkt_ = nullptr;

    // Charts
    MiniPlot* chart_alt_  = nullptr;
    MiniPlot* chart_cte_  = nullptr;
    MiniPlot* chart_thr_  = nullptr;
    MiniPlot* chart_elev_ = nullptr;

    // Log
    QFrame*    log_panel_ = nullptr;
    QTextEdit* log_text_  = nullptr;

    // Listes pour theming
    QVector<QLabel*>  panel_titles_;
    QVector<QLabel*>  row_labels_;
    QVector<QFrame*>  all_panels_;
};

} // namespace visualization
} // namespace sil