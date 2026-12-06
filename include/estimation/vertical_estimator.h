#ifndef ESTIMATION_VERTICAL_ESTIMATOR_H
#define ESTIMATION_VERTICAL_ESTIMATOR_H

#include "estimator_config.h"
#include "vector_types.h"

namespace Common {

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

    explicit VerticalEstimator(const EstimatorConfig& cfg = EstimatorConfig());

    void reset();
    void predict(float dt, bool on_pad);
    void updateAccel(const Vector3D& f_body, const Quaternion& q, float R);
    void updatePad();
    // Applies the transonic gate once, then the innovation gate to each
    // valid sample in order. used[i] is set to whether sample i was applied.
    // Returns whether the transonic gate was active.
    bool updateBaros(const BaroSample (&samples)[NUM_BARO],
                     bool (&used)[NUM_BARO]);

    float altitude() const { return x_[H]; }
    float velocity() const { return x_[V]; }
    float acceleration() const { return x_[A]; }
    float state(int i) const { return x_[i]; }
    float covariance(int i, int j) const { return P_[i][j]; }

private:
    EstimatorConfig cfg_;
    float x_[N];
    float P_[N][N];
    int n_rej_[NUM_BARO];

    void scalarUpdate(const float (&Hrow)[N], float z, float R);
    bool gatedUpdate(const float (&Hrow)[N], float z, float R, int& n_rej);
};

} // namespace Common

#endif
