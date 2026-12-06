#ifndef ESTIMATION_BARO_ALTITUDE_H
#define ESTIMATION_BARO_ALTITUDE_H

namespace Common {
// Altitude above the pad from pressure, using the measured pad pressure and
// temperature and an assumed lapse rate (hypsometric equation).
float baroAltitude(float p_pa, float p_pad_pa, float T_pad_c,
                   float lapse_k_per_m);
} // namespace Common

#endif
