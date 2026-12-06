#include "baro_altitude.h"

#include <cmath>

namespace Common {
float baroAltitude(float p_pa, float p_pad_pa, float T_pad_c,
                   float lapse_k_per_m) {
    constexpr float R_AIR = 287.05f; // J/(kg K)
    constexpr float G0 = 9.80665f;   // m/s^2
    const float T0 = T_pad_c + 273.15f;
    const float exponent = R_AIR * lapse_k_per_m / G0;
    return T0 / lapse_k_per_m * (1.0f - std::pow(p_pa / p_pad_pa, exponent));
}
} // namespace Common
