#pragma once
#include "IEstimator.hpp"
#include <array>
#include <cmath>
#include <algorithm>

namespace sil {
namespace estimation {

/**
 * @brief Parametres de l'EKF -- definis hors de la classe pour eviter
 *        le probleme GCC "default member initializer required before end
 *        of enclosing class" avec les valeurs par defaut de constructeur.
 */
struct EKFConfig {
    double q_pos   = 0.01;   // m2/s    bruit processus position
    double q_vel   = 0.10;   // (m/s)2/s bruit processus vitesse
    double q_pitch = 0.01;   // rad2/s  bruit processus pitch
    double q_bias  = 0.001;  // (m/s2)2/s bruit processus biais
    double r_gps_x = 4.0;    // m2      variance GPS x (sigma=2m)
    double r_gps_y = 2.25;   // m2      variance GPS y (sigma=1.5m)
    double r_alt   = 0.09;   // m2      variance altimetre (sigma=0.3m)
};

/**
 * @brief EKF pour drone 2D -- vecteur d'etat X = [x, y, vx, vy, pitch, bias_ax]
 *
 * Propagation (IMU 100 Hz) :
 *   x_dot     = vx
 *   y_dot     = vy
 *   vx_dot    = (ax_meas - bias_ax) * cos(pitch)
 *   vy_dot    = ay_meas - g
 *   pitch_dot = omega_meas
 *   bias_dot  = 0  (modele biais constant)
 *
 * Mises a jour :
 *   GPS (10 Hz)      -> observe [x, y]
 *   Altimetre (50Hz) -> observe [y]
 *
 * Implementation : matrices 6x6 row-major (portabilite Windows/Linux).
 */
class ExtendedKalmanFilter : public IEstimator {
public:
    static constexpr int N = 6;
    using Mat = std::array<double, N*N>;
    using Vec = std::array<double, N>;

    explicit ExtendedKalmanFilter(const EKFConfig& cfg = EKFConfig())
        : cfg_(cfg)
    {
        reset();
    }

    const EstimatedState& update(const SensorBundle& s, double dt) override {
        if (s.imu.valid)  predict(s.imu, dt);
        if (s.gps.valid)  updateGps(s.gps);
        if (s.alt.valid)  updateAlt(s.alt);

        if (x_[1] < 0.0) { x_[1] = 0.0; x_[3] = 0.0; }

        state_.x       = x_[0];
        state_.y       = x_[1];
        state_.vx      = x_[2];
        state_.vy      = x_[3];
        state_.pitch   = x_[4];
        state_.bias_ax = x_[5];
        return state_;
    }

    void reset() override {
        state_ = EstimatedState{};
        x_.fill(0.0);
        P_.fill(0.0);
        P_[0*N+0] = 10.0;
        P_[1*N+1] =  5.0;
        P_[2*N+2] =  2.0;
        P_[3*N+3] =  2.0;
        P_[4*N+4] =  0.1;
        P_[5*N+5] =  0.5;
    }

    const char* getName()        const override { return "EKF"; }
    double      getCovDiag(int i) const         { return P_[i*N+i]; }

private:

    void predict(const sensors::ImuMeasurement& imu, double dt) {
        const double ax    = imu.ax - x_[5];
        const double ay    = imu.ay - gravity_;
        const double omega = imu.omega;
        const double pitch = x_[4];

        Vec xn;
        xn[0] = x_[0] + x_[2] * dt;
        xn[1] = x_[1] + x_[3] * dt;
        xn[2] = x_[2] + ax * std::cos(pitch) * dt;
        xn[3] = x_[3] + ay * dt;
        xn[4] = x_[4] + omega * dt;
        xn[5] = x_[5];
        x_ = xn;

        // Jacobien F = I + df/dx * dt
        Mat F; F.fill(0.0);
        for (int i = 0; i < N; ++i) F[i*N+i] = 1.0;
        F[0*N+2] = dt;
        F[1*N+3] = dt;
        F[2*N+4] = -ax * std::sin(pitch) * dt;
        F[2*N+5] = -std::cos(pitch) * dt;

        Mat Q; Q.fill(0.0);
        Q[0*N+0] = cfg_.q_pos   * dt;
        Q[1*N+1] = cfg_.q_pos   * dt;
        Q[2*N+2] = cfg_.q_vel   * dt;
        Q[3*N+3] = cfg_.q_vel   * dt;
        Q[4*N+4] = cfg_.q_pitch * dt;
        Q[5*N+5] = cfg_.q_bias  * dt;

        P_ = matAdd(matMul(matMul(F, P_), matTranspose(F)), Q);
    }

    void updateGps(const sensors::GpsMeasurement& gps) {
        const double ix = gps.x - x_[0];
        const double iy = gps.y - x_[1];

        const double S00 = P_[0*N+0] + cfg_.r_gps_x;
        const double S01 = P_[0*N+1];
        const double S10 = P_[1*N+0];
        const double S11 = P_[1*N+1] + cfg_.r_gps_y;
        const double det = S00*S11 - S01*S10;
        if (std::abs(det) < 1e-12) return;

        const double Si00 =  S11 / det;
        const double Si01 = -S01 / det;
        const double Si10 = -S10 / det;
        const double Si11 =  S00 / det;

        for (int i = 0; i < N; ++i) {
            const double ph0 = P_[i*N+0];
            const double ph1 = P_[i*N+1];
            const double K0  = ph0*Si00 + ph1*Si10;
            const double K1  = ph0*Si01 + ph1*Si11;
            x_[i] += K0*ix + K1*iy;
            for (int j = 0; j < N; ++j)
                P_[i*N+j] -= K0*P_[0*N+j] + K1*P_[1*N+j];
        }
    }

    void updateAlt(const sensors::AltimeterMeasurement& alt) {
        const double innov = alt.altitude - x_[1];
        const double S     = P_[1*N+1] + cfg_.r_alt;
        if (std::abs(S) < 1e-12) return;

        for (int i = 0; i < N; ++i) {
            const double K = P_[i*N+1] / S;
            x_[i] += K * innov;
            for (int j = 0; j < N; ++j)
                P_[i*N+j] -= K * P_[1*N+j];
        }
    }

    static Mat matMul(const Mat& A, const Mat& B) {
        Mat C; C.fill(0.0);
        for (int i = 0; i < N; ++i)
            for (int k = 0; k < N; ++k)
                for (int j = 0; j < N; ++j)
                    C[i*N+j] += A[i*N+k] * B[k*N+j];
        return C;
    }

    static Mat matTranspose(const Mat& A) {
        Mat T; T.fill(0.0);
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < N; ++j)
                T[j*N+i] = A[i*N+j];
        return T;
    }

    static Mat matAdd(const Mat& A, const Mat& B) {
        Mat C;
        for (int i = 0; i < N*N; ++i) C[i] = A[i] + B[i];
        return C;
    }

    EKFConfig cfg_;
    Vec       x_;
    Mat       P_;

    static constexpr double gravity_ = 9.81;
};

} // namespace estimation
} // namespace sil