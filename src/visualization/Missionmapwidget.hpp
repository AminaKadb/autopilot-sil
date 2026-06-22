#pragma once
#include <QWidget>
#include <QPainter>
#include <QPainterPath>
#include <cmath>
#include "SilDataModel.hpp"

namespace sil {
namespace visualization {

/**
 * @brief Carte de mission 2D — element principal du GCS.
 *
 * Affiche :
 *   - Trajectoire reelle  : ligne bleue continue
 *   - Trajectoire EKF     : ligne orange pointillee
 *   - Waypoints           : cercles gris
 *   - Waypoint actif      : cercle vert
 *   - UAV                 : triangle bleu oriente selon le pitch
 *   - Vecteur vitesse     : fleche bleue
 *   - Vecteur vent        : fleche orange pointillee
 *
 * Auto-zoom : la carte s'adapte a l'etendue de la trajectoire.
 */
class MissionMapWidget : public QWidget {
    Q_OBJECT

public:
    explicit MissionMapWidget(SilDataModel* model, QWidget* parent = nullptr)
        : QWidget(parent), model_(model)
    {
        setMinimumSize(300, 200);
    }

    void setDarkTheme(bool dark) { dark_ = dark; update(); }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);

        const QColor bg    = dark_ ? QColor(0x0d, 0x11, 0x17)
                                   : QColor(0xf5, 0xf3, 0xee);
        const QColor grid  = dark_ ? QColor(0x21, 0x26, 0x2d)
                                   : QColor(0xd3, 0xd1, 0xc7);
        p.fillRect(rect(), bg);

        // Calculer les bornes
        computeBounds();

        // Grille
        p.setPen(QPen(grid, 0.5, Qt::DashLine));
        for (int gx = 0; gx <= 4; ++gx) {
            const int px = margin_ + gx * (width()  - 2*margin_) / 4;
            p.drawLine(px, margin_, px, height() - margin_);
        }
        for (int gy = 0; gy <= 3; ++gy) {
            const int py = margin_ + gy * (height() - 2*margin_) / 3;
            p.drawLine(margin_, py, width() - margin_, py);
        }

        // Trajectoire EKF (orange pointillee)
        if (model_->traj_est.size() > 1) {
            QPen pen(QColor(0xd2, 0x99, 0x22), 1.5, Qt::DashLine);
            p.setPen(pen);
            QPolygonF poly;
            for (const auto& pt : model_->traj_est)
                poly << worldToScreen(pt.x(), pt.y());
            p.drawPolyline(poly);
        }

        // Trajectoire reelle (bleu)
        if (model_->traj_true.size() > 1) {
            p.setPen(QPen(QColor(0x58, 0xa6, 0xff), 2.0));
            QPolygonF poly;
            for (const auto& pt : model_->traj_true)
                poly << worldToScreen(pt.x(), pt.y());
            p.drawPolyline(poly);
        }

        // Waypoints
        for (const auto& wp : model_->waypoints) {
            const QPointF s = worldToScreen(wp.x, wp.y);
            if (wp.active) {
                p.setBrush(QColor(0x0d, 0x2b, 0x1f));
                p.setPen(QPen(QColor(0x3f, 0xb9, 0x50), 2.0));
                p.drawEllipse(s, 8.0, 8.0);
                p.setPen(QPen(QColor(0x3f, 0xb9, 0x50), 1));
                p.setFont(QFont("monospace", 8));
                p.drawText(s.x() + 10, s.y() - 2,
                           QString("WP%1").arg(wp.index));
            } else if (wp.done) {
                p.setBrush(Qt::NoBrush);
                p.setPen(QPen(QColor(0x48, 0x4f, 0x58), 1.2));
                p.drawEllipse(s, 5.0, 5.0);
                p.setPen(QColor(0x48, 0x4f, 0x58));
                p.setFont(QFont("monospace", 7));
                p.drawText(s.x() + 7, s.y() + 3,
                           QString("WP%1").arg(wp.index));
            } else {
                p.setBrush(Qt::NoBrush);
                p.setPen(QPen(QColor(0x48, 0x4f, 0x58), 1.2));
                p.drawEllipse(s, 5.0, 5.0);
                p.setPen(QColor(0x48, 0x4f, 0x58));
                p.setFont(QFont("monospace", 7));
                p.drawText(s.x() + 7, s.y() + 3,
                           QString("WP%1").arg(wp.index));
            }
        }

        // UAV (triangle oriente selon le pitch)
        const QPointF uav = worldToScreen(model_->x_true, model_->y_true);
        drawUAV(p, uav, model_->pitch_deg);

        // Vecteur vitesse
        if (std::abs(model_->vx_true) > 0.5) {
            const double scale = 3.0;
            const QPointF tip = worldToScreen(
                model_->x_true + model_->vx_true * scale,
                model_->y_true + model_->vy_true * scale);
            p.setPen(QPen(QColor(0x58, 0xa6, 0xff), 1.5));
            drawArrow(p, uav, tip, QColor(0x58, 0xa6, 0xff));
            p.setFont(QFont("monospace", 7));
            p.setPen(QColor(0x58, 0xa6, 0xff));
            p.drawText(tip.x() + 3, tip.y() + 3, "v");
        }

        // Vecteur vent
        const double wscale = 5.0;
        const QPointF wind_tip = worldToScreen(
            model_->x_true + model_->wind_vx * wscale,
            model_->y_true + model_->wind_vy * wscale);
        p.setPen(QPen(QColor(0xd2, 0x99, 0x22), 1.0, Qt::DashLine));
        drawArrow(p, uav, wind_tip, QColor(0xd2, 0x99, 0x22));
        p.setFont(QFont("monospace", 7));
        p.setPen(QColor(0xd2, 0x99, 0x22));
        p.drawText(wind_tip.x() + 3, wind_tip.y() + 3, "wind");

        // Legende
        drawLegend(p);
    }

private:
    void computeBounds() {
        xmin_ = -20; xmax_ = 500;
        ymin_ = -5;  ymax_ = 80;
        for (const auto& pt : model_->traj_true) {
            xmin_ = std::min(xmin_, pt.x() - 20);
            xmax_ = std::max(xmax_, pt.x() + 20);
            ymin_ = std::min(ymin_, pt.y() - 5);
            ymax_ = std::max(ymax_, pt.y() + 10);
        }
        for (const auto& wp : model_->waypoints) {
            xmin_ = std::min(xmin_, wp.x - 20);
            xmax_ = std::max(xmax_, wp.x + 20);
            ymin_ = std::min(ymin_, wp.y - 5);
            ymax_ = std::max(ymax_, wp.y + 10);
        }
    }

    QPointF worldToScreen(double x, double y) const {
        const double W = width()  - 2.0 * margin_;
        const double H = height() - 2.0 * margin_;
        const double sx = margin_ + (x - xmin_) / (xmax_ - xmin_) * W;
        // Y inversé : y positif = haut ecran
        const double sy = margin_ + H - (y - ymin_) / (ymax_ - ymin_) * H;
        return QPointF(sx, sy);
    }

    void drawUAV(QPainter& p, const QPointF& pos, double pitch_deg) {
        p.save();
        p.translate(pos);
        p.rotate(-pitch_deg);
        QPolygonF tri;
        tri << QPointF(0, -10)
            << QPointF(-7, 7)
            << QPointF(7, 7);
        p.setBrush(QColor(0x37, 0x8a, 0xdd));
        p.setPen(QPen(QColor(0x58, 0xa6, 0xff), 1));
        p.drawPolygon(tri);
        p.restore();
    }

    void drawArrow(QPainter& p, const QPointF& from,
                   const QPointF& to, const QColor& color)
    {
        p.drawLine(from, to);
        const double dx = to.x() - from.x();
        const double dy = to.y() - from.y();
        const double len = std::sqrt(dx*dx + dy*dy);
        if (len < 1.0) return;
        const double ux = dx / len, uy = dy / len;
        const double arrow = 6.0;
        QPolygonF head;
        head << to
             << QPointF(to.x() - arrow*(ux - 0.5*uy),
                        to.y() - arrow*(uy + 0.5*ux))
             << QPointF(to.x() - arrow*(ux + 0.5*uy),
                        to.y() - arrow*(uy - 0.5*ux));
        p.setBrush(color);
        p.setPen(Qt::NoPen);
        p.drawPolygon(head);
    }

    void drawLegend(QPainter& p) {
        const QColor leg_bg = dark_ ? QColor(0x16, 0x1b, 0x22)
                                    : QColor(0xff, 0xff, 0xff);
        const QColor leg_br = dark_ ? QColor(0x30, 0x36, 0x3d)
                                    : QColor(0xd3, 0xd1, 0xc7);
        p.setBrush(leg_bg);
        p.setPen(QPen(leg_br, 0.5));
        p.drawRoundedRect(margin_, height() - margin_ - 56,
                          76, 52, 3, 3);

        const int lx = margin_ + 6;
        int ly = height() - margin_ - 48;
        const QFont f("monospace", 7);
        p.setFont(f);

        // Ligne bleue
        p.setPen(QPen(QColor(0x58, 0xa6, 0xff), 2));
        p.drawLine(lx, ly+2, lx+14, ly+2);
        p.setPen(dark_ ? QColor(0x7d, 0x85, 0x90) : QColor(0x5f, 0x5e, 0x5a));
        p.drawText(lx+18, ly+6, "traj. reelle");
        ly += 14;

        // Ligne orange
        p.setPen(QPen(QColor(0xd2, 0x99, 0x22), 1, Qt::DashLine));
        p.drawLine(lx, ly+2, lx+14, ly+2);
        p.setPen(dark_ ? QColor(0x7d, 0x85, 0x90) : QColor(0x5f, 0x5e, 0x5a));
        p.drawText(lx+18, ly+6, "EKF estim.");
        ly += 14;

        // Cercle vert WP actif
        p.setBrush(QColor(0x0d, 0x2b, 0x1f));
        p.setPen(QPen(QColor(0x3f, 0xb9, 0x50), 1.5));
        p.drawEllipse(QPoint(lx+7, ly+2), 4, 4);
        p.setPen(dark_ ? QColor(0x7d, 0x85, 0x90) : QColor(0x5f, 0x5e, 0x5a));
        p.drawText(lx+18, ly+6, "WP actif");
        ly += 14;

        // Triangle UAV
        QPolygonF tri;
        tri << QPointF(lx+7, ly-4)
            << QPointF(lx+3, ly+4)
            << QPointF(lx+11, ly+4);
        p.setBrush(QColor(0x37, 0x8a, 0xdd));
        p.setPen(Qt::NoPen);
        p.drawPolygon(tri);
        p.setPen(dark_ ? QColor(0x7d, 0x85, 0x90) : QColor(0x5f, 0x5e, 0x5a));
        p.drawText(lx+18, ly+6, "UAV");
    }

    SilDataModel* model_;
    bool          dark_   = true;
    double        xmin_   = 0, xmax_ = 500;
    double        ymin_   = 0, ymax_  = 80;
    int           margin_ = 12;
};

} // namespace visualization
} // namespace sil