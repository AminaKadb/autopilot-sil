#pragma once
#include <QObject>
#include <QUdpSocket>
#include <QTimer>
#include <QElapsedTimer>
#include "SilDataModel.hpp"
#include "../../src/core/SilFrame.hpp"

namespace sil {
namespace visualization {

/**
 * @brief Recepteur UDP Qt — reçoit les SilFrame et alimente SilDataModel.
 *
 * Tourne dans le thread Qt principal.
 * QUdpSocket emet readyRead() quand un paquet arrive.
 * On deserialise la SilFrame et on met a jour le modele.
 *
 * Frequence mesuree : compteur de paquets / secondes ecoulees.
 */
class UdpReceiver : public QObject {
    Q_OBJECT

public:
    explicit UdpReceiver(SilDataModel* model,
                         uint16_t port = 9999,
                         QObject* parent = nullptr)
        : QObject(parent), model_(model), port_(port)
    {
        socket_ = new QUdpSocket(this);
        connect(socket_, &QUdpSocket::readyRead,
                this,    &UdpReceiver::onDataReady);

        // Timer 1 Hz pour calculer les frequences
        freq_timer_ = new QTimer(this);
        connect(freq_timer_, &QTimer::timeout,
                this,        &UdpReceiver::updateFrequencies);
        freq_timer_->start(1000);

        elapsed_.start();
    }

    bool start() {
        if (!socket_->bind(QHostAddress::LocalHost, port_)) {
            return false;
        }
        return true;
    }

    void stop() { socket_->close(); }

private slots:
    void onDataReady() {
        while (socket_->hasPendingDatagrams()) {
            QByteArray buf;
            buf.resize(static_cast<int>(sizeof(core::SilFrame)));

            const qint64 n = socket_->readDatagram(
                buf.data(), buf.size());

            if (n != sizeof(core::SilFrame)) continue;

            core::SilFrame frame;
            core::deserialize(
                reinterpret_cast<const uint8_t*>(buf.constData()),
                frame);

            // Latence : ecart timestamp_us vs now
            const int64_t now_us = QElapsedTimer().isValid() ? 0 : 0;
            (void)now_us;

            // Detection perte de paquets
            uint32_t& last_seq = (frame.process_id == core::PID_PLANT)
                                 ? last_seq_plant_ : last_seq_autopilot_;
            bool& seq_valid    = (frame.process_id == core::PID_PLANT)
                                 ? seq_valid_plant_ : seq_valid_autopilot_;

            if (seq_valid) {
                const uint32_t expected = last_seq + 1;
                if (frame.sequence_id > expected)
                    model_->pkt_lost += frame.sequence_id - expected;
            }
            last_seq  = frame.sequence_id;
            seq_valid = true;
            ++pkt_count_;
            ++model_->pkt_total;

            // Dispatcher selon le type de message
            switch (frame.msg_type) {
                case core::MsgType::TELEMETRY:
                    parseTelemetry(frame);
                    break;
                case core::MsgType::STATE_FRAME:
                    parseStateFrame(frame);
                    break;
                default:
                    break;
            }

            emit model_->dataUpdated();
        }
    }

    void updateFrequencies() {
        const double elapsed_s = elapsed_.elapsed() / 1000.0;
        if (elapsed_s > 0.0)
            model_->hz_udp = pkt_count_ / elapsed_s;
        pkt_count_ = 0;
        elapsed_.restart();
    }

private:
    void parseTelemetry(const core::SilFrame& f) {
        // Convention payload TELEMETRY :
        // [0]=x_true [1]=y_true [2]=vx_true [3]=vy_true
        // [4]=thrust [5]=elevator [6]=wp_index [7]=cte
        model_->x_true    = f.payload[0];
        model_->y_true    = f.payload[1];
        model_->vx_true   = f.payload[2];
        model_->vy_true   = f.payload[3];
        model_->thrust    = f.payload[4];
        model_->elevator  = f.payload[5];
        //model_->wp_current= static_cast<int>(f.payload[6]);
        model_->cross_track = f.payload[7];
        model_->sim_time_s = f.timestamp_us / 1e6;

        model_->traj_true.append(
            QPointF(model_->x_true, model_->y_true));
        if (model_->traj_true.size() > 20000)
            model_->traj_true.removeFirst();

        model_->pushHistory(
            model_->y_true, model_->cross_track,
            model_->thrust, model_->elevator, model_->err_pos);
    }

    void parseStateFrame(const core::SilFrame& f) {
        // Convention payload STATE_FRAME :
        // [0]=x_est [1]=y_est [2]=vx_est [3]=vy_est
        // [4]=pitch [5]=omega [6]=bias_ax [7]=cov_y
        model_->x_est    = f.payload[0];
        model_->y_est    = f.payload[1];
        model_->vx_est   = f.payload[2];
        model_->vy_est   = f.payload[3];
        double p = f.payload[4];
        while (p >  180.0) p -= 360.0;
        while (p < -180.0) p += 360.0;
        model_->pitch_deg = p;
        model_->wp_current = static_cast<int>(f.payload[5]);
        // Mettre a jour l'etat des waypoints pour la timeline
        for (auto& wp : model_->waypoints) {
            wp.active = (wp.index == model_->wp_current);
            wp.done   = (wp.index <  model_->wp_current);
        }
       
        model_->omega    = f.payload[5];
        model_->bias_ax  = f.payload[6];
        model_->cov_y    = f.payload[7];

        model_->err_pos = std::sqrt(
            (model_->x_est - model_->x_true) *
            (model_->x_est - model_->x_true) +
            (model_->y_est - model_->y_true) *
            (model_->y_est - model_->y_true));

        model_->traj_est.append(
            QPointF(model_->x_est, model_->y_est));
        if (model_->traj_est.size() > 20000)
            model_->traj_est.removeFirst();

        model_->ekf_converged = (model_->cov_y < 0.1);
    }

    SilDataModel* model_;
    QUdpSocket*   socket_;
    QTimer*       freq_timer_;
    QElapsedTimer elapsed_;
    uint16_t      port_;
    uint32_t      last_seq_plant_      = 0;
    uint32_t      last_seq_autopilot_  = 0;
    bool          seq_valid_plant_     = false;
    bool          seq_valid_autopilot_ = false;
    int           pkt_count_     = 0;
};

} // namespace visualization
} // namespace sil