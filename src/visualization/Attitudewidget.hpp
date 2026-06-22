#pragma once
#include <QWidget>
#include <QPainter>
#include <QPainterPath>
#include <cmath>
#include "SilDataModel.hpp"

namespace sil {
namespace visualization {

/**
 * @brief Horizon artificiel (Attitude Indicator).
 *
 * Convention :
 *   - Demi-disque bleu : ciel
 *   - Demi-disque brun : sol
 *   - Lignes dorées    : repère avion fixe
 *   - Le fond tourne selon le pitch
 */
class AttitudeWidget : public QWidget {
    Q_OBJECT

public:
    explicit AttitudeWidget(SilDataModel* model, QWidget* parent = nullptr)
        : QWidget(parent), model_(model)
    {
        setMinimumSize(100, 100);
    }

    void setDarkTheme(bool dark) { dark_ = dark; update(); }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);

        const int   W     = width();
        const int   H     = height();
        const int   cx    = W / 2;
        const int   cy    = H / 2;
        const int   R     = std::min(W, H) / 2 - 4;
        const double pitch = model_->pitch_deg;

        // Clip au cercle
        QPainterPath clip;
        clip.addEllipse(cx - R, cy - R, 2*R, 2*R);
        p.setClipPath(clip);

        // Rotation selon le pitch (deplacement vertical)
        // pitch > 0 = nose-up : le sol descend, le ciel monte
        const double pixel_per_deg = R / 30.0;
        const double offset = pitch * pixel_per_deg;

        // Ciel
        p.fillRect(cx - R, cy - R,
                   2*R, R + static_cast<int>(offset),
                   dark_ ? QColor(0x1a, 0x3a, 0x6a) : QColor(0x5b, 0x9b, 0xd5));

        // Sol
        p.fillRect(cx - R, cy + static_cast<int>(offset),
                   2*R, R - static_cast<int>(offset),
                   dark_ ? QColor(0x5a, 0x35, 0x10) : QColor(0x8b, 0x65, 0x3a));

        // Ligne d'horizon
        p.setClipping(false);
        p.setClipPath(clip);
        p.setPen(QPen(QColor(0x88, 0x87, 0x80), 1.2));
        p.drawLine(cx - R, cy + static_cast<int>(offset),
                   cx + R, cy + static_cast<int>(offset));

        // Repere avion fixe (doré)
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(0xf0, 0xc0, 0x40));

        // Ailes gauche et droite
        const int arm = R * 3 / 8;
        const int h   = 4;
        p.drawRect(cx - arm - 10, cy - h/2, arm, h);
        p.drawRect(cx + 10,       cy - h/2, arm, h);

        // Triangle central
        QPolygon tri;
        tri << QPoint(cx,    cy - 8)
            << QPoint(cx - 6, cy + 4)
            << QPoint(cx + 6, cy + 4);
        p.drawPolygon(tri);

        // Cercle central
        p.setBrush(QColor(0xf0, 0xc0, 0x40));
        p.drawEllipse(QPoint(cx, cy), 3, 3);

        // Bordure cercle
        p.setClipping(false);
        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(dark_ ? QColor(0x30, 0x36, 0x3d)
                             : QColor(0xd3, 0xd1, 0xc7), 2));
        p.drawEllipse(cx - R, cy - R, 2*R, 2*R);

        // Valeur numerique
        p.setPen(dark_ ? Qt::white : Qt::black);
        p.setFont(QFont("monospace", 9));
        p.drawText(rect(), Qt::AlignBottom | Qt::AlignHCenter,
                   QString("pitch %1°").arg(pitch, 0, 'f', 1));
    }

private:
    SilDataModel* model_;
    bool          dark_ = true;
};

} // namespace visualization
} // namespace sil