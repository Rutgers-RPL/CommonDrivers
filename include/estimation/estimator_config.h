#ifndef ESTIMATION_ESTIMATOR_CONFIG_H
#define ESTIMATION_ESTIMATOR_CONFIG_H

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
    float P0[6] = {0.01f, 0.001f, 0.01f, 1.0f, 100.0f, 100.0f};
};
} // namespace Common

#endif
