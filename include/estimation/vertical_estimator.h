#ifndef ESTIMATION_VERTICAL_ESTIMATOR_H
#define ESTIMATION_VERTICAL_ESTIMATOR_H

#include <array>

#include "vector_types.h"

namespace Common {

struct EstimatorConfig {
    float g = 9.81f;                // m/s^2
    float sigma_j = 100.0f;         // jerk, m/s^3
    float q_acc_bias_pad = 1e-3f;   // (m/s^2)/sqrt(s)
    float q_acc_bias_flight = 0.1f; // (m/s^2)/sqrt(s)
    float q_baro_bias = 0.1f;       // m/sqrt(s)
    float R_pad = 0.01f;            // pad pseudo-measurement variance
    float v_trans_lo = 150.0f;      // m/s, baro transonic gate
    float v_trans_hi = 410.0f;      // m/s
    float n_sigma = 3.0f;           // innovation gate width
    int max_rej = 25;               // accept after this many rejections
    std::array<float, 6> P0 = {0.01f, 0.001f, 0.01f, 1.0f, 100.0f, 100.0f};
};

// Altitude above the pad from pressure, using the measured pad pressure and
// temperature and an assumed lapse rate (hypsometric equation).
float baroAltitude(float p_pa, float p_pad_pa, float T_pad_c,
                   float lapse_k_per_m);

// One barometer reading for a filter step.
struct BaroSample {
    bool valid; // new reading this step and within the sensor's range
    float z_m;  // altitude above the pad, m
    float R;    // variance, m^2
};

// Vertical Kalman filter.
// State: altitude, velocity, acceleration, accel bias, baro 0 bias,
// baro 1 bias. All values relative to the pad, SI units, Earth z up.
class VerticalEstimator {
public:
    static constexpr int N = 6;
    static constexpr int NUM_BARO = 2;
    enum Index { H = 0, V, A, B_ACC, B_BARO0, B_BARO1 };

    using Vec = std::array<float, N>;
    using Mat = std::array<Vec, N>;

    explicit VerticalEstimator(const EstimatorConfig& cfg = EstimatorConfig());

    void reset();
    void predict(float dt, bool on_pad);
    void updateAccel(const Vector3D& f_body, const Quaternion& q, float R);
    void updatePad();
    // Applies the transonic gate once, then the innovation gate to each
    // valid sample in order. used[i] is set to whether sample i was applied.
    // Returns whether the transonic gate was active.
    bool updateBaros(const std::array<BaroSample, NUM_BARO>& samples,
                     std::array<bool, NUM_BARO>& used);

    float altitude() const { return x_[H]; }
    float velocity() const { return x_[V]; }
    float acceleration() const { return x_[A]; }
    float state(int i) const { return x_[i]; }
    float covariance(int i, int j) const { return P_[i][j]; }

private:
    EstimatorConfig cfg_;
    Vec x_{};
    Mat P_{};
    std::array<int, NUM_BARO> n_rej_{};

    void scalarUpdate(const Vec& Hrow, float z, float R);
    bool gatedUpdate(const Vec& Hrow, float z, float R, int& n_rej);
};

} // namespace Common

#endif
