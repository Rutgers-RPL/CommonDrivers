#include "vertical_estimator.h"

#include <cmath>

namespace Common {
namespace {
constexpr int N = VerticalEstimator::N;
using Vec = VerticalEstimator::Vec;
using Mat = VerticalEstimator::Mat;

constexpr Vec H_ACC = {0, 0, 1, 1, 0, 0};
constexpr std::array<Vec, VerticalEstimator::NUM_BARO> H_BARO = {{
    {1, 0, 0, 0, 1, 0},
    {1, 0, 0, 0, 0, 1},
}};
constexpr Vec H_ALT = {1, 0, 0, 0, 0, 0};
constexpr Vec H_VEL = {0, 1, 0, 0, 0, 0};
} // namespace

float baroAltitude(float p_pa, float p_pad_pa, float T_pad_c,
                   float lapse_k_per_m) {
    constexpr float R_AIR = 287.05f; // J/(kg K)
    constexpr float G0 = 9.80665f;   // m/s^2
    const float T0 = T_pad_c + 273.15f;
    const float exponent = R_AIR * lapse_k_per_m / G0;
    return T0 / lapse_k_per_m * (1.0f - std::pow(p_pa / p_pad_pa, exponent));
}

VerticalEstimator::VerticalEstimator(const EstimatorConfig& cfg) : cfg_(cfg) {
    reset();
}

void VerticalEstimator::reset() {
    x_ = {};
    P_ = {};
    n_rej_ = {};
    for (int i = 0; i < N; i++)
        P_[i][i] = cfg_.P0[i];
}

void VerticalEstimator::predict(float dt, bool on_pad) {
    // F: constant acceleration for h, v, a; biases constant
    Mat F{};
    for (int i = 0; i < N; i++)
        F[i][i] = 1.0f;
    F[H][V] = dt;
    F[H][A] = 0.5f * dt * dt;
    F[V][A] = dt;

    // Q: white jerk on h, v, a; random walk on biases
    const std::array<float, 3> G = {dt * dt * dt / 6.0f, 0.5f * dt * dt, dt};
    const float sj2 = cfg_.sigma_j * cfg_.sigma_j;
    Mat Q{};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            Q[i][j] = sj2 * G[i] * G[j];
    const float q_acc = on_pad ? cfg_.q_acc_bias_pad : cfg_.q_acc_bias_flight;
    Q[B_ACC][B_ACC] = q_acc * q_acc * dt;
    Q[B_BARO0][B_BARO0] = cfg_.q_baro_bias * cfg_.q_baro_bias * dt;
    Q[B_BARO1][B_BARO1] = cfg_.q_baro_bias * cfg_.q_baro_bias * dt;

    // x = F x
    Vec xn{};
    for (int i = 0; i < N; i++)
        for (int k = 0; k < N; k++)
            xn[i] += F[i][k] * x_[k];
    x_ = xn;

    // P = F P F' + Q
    Mat FP{};
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
            for (int k = 0; k < N; k++)
                FP[i][j] += F[i][k] * P_[k][j];
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            float s = 0.0f;
            for (int k = 0; k < N; k++)
                s += FP[i][k] * F[j][k];
            P_[i][j] = s + Q[i][j];
        }
}

void VerticalEstimator::scalarUpdate(const Vec& Hrow, float z, float R) {
    Vec PHt{};
    for (int i = 0; i < N; i++)
        for (int k = 0; k < N; k++)
            PHt[i] += P_[i][k] * Hrow[k];

    float S = R;
    float Hx = 0.0f;
    for (int k = 0; k < N; k++) {
        S += Hrow[k] * PHt[k];
        Hx += Hrow[k] * x_[k];
    }

    Vec K{};
    for (int i = 0; i < N; i++)
        K[i] = PHt[i] / S;

    const float r = z - Hx;
    for (int i = 0; i < N; i++)
        x_[i] += K[i] * r;

    // P = (I - K H) P
    Vec HP{};
    for (int j = 0; j < N; j++)
        for (int k = 0; k < N; k++)
            HP[j] += Hrow[k] * P_[k][j];
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
            P_[i][j] -= K[i] * HP[j];
}

bool VerticalEstimator::gatedUpdate(const Vec& Hrow, float z, float R,
                                    int& n_rej) {
    float S = R;
    float Hx = 0.0f;
    for (int i = 0; i < N; i++) {
        Hx += Hrow[i] * x_[i];
        for (int j = 0; j < N; j++)
            S += Hrow[i] * P_[i][j] * Hrow[j];
    }
    const float r = z - Hx;

    if (std::fabs(r) <= cfg_.n_sigma * std::sqrt(S) || n_rej >= cfg_.max_rej) {
        scalarUpdate(Hrow, z, R);
        n_rej = 0;
        return true;
    }
    n_rej++;
    return false;
}

void VerticalEstimator::updateAccel(const Vector3D& f_body, const Quaternion& q,
                                    float R) {
    const float a_up = rotate(q, f_body).z - cfg_.g;
    scalarUpdate(H_ACC, a_up, R);
}

void VerticalEstimator::updatePad() {
    scalarUpdate(H_ALT, 0.0f, cfg_.R_pad);
    scalarUpdate(H_VEL, 0.0f, cfg_.R_pad);
}

bool VerticalEstimator::updateBaros(
    const std::array<BaroSample, NUM_BARO>& samples,
    std::array<bool, NUM_BARO>& used) {
    const bool transonic = x_[V] > cfg_.v_trans_lo && x_[V] < cfg_.v_trans_hi;
    for (int k = 0; k < NUM_BARO; k++) {
        used[k] = false;
        if (samples[k].valid && !transonic)
            used[k] =
                gatedUpdate(H_BARO[k], samples[k].z_m, samples[k].R, n_rej_[k]);
    }
    return transonic;
}

} // namespace Common
