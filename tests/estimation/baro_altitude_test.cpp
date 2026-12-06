#include "baro_altitude.h"

#include <cmath>
#include <gtest/gtest.h>

namespace Common {
TEST(BaroAltitudeTest, ZeroAtPadPressure) {
    EXPECT_FLOAT_EQ(0.0f, baroAltitude(85600.0f, 85600.0f, 35.0f, 0.0065f));
}

// Forward model: pressure at height h in a linear-lapse atmosphere, then
// convert back and check we recover h.
TEST(BaroAltitudeTest, InvertsLinearLapseAtmosphere) {
    const double p_pad = 85600.0, T0 = 35.0 + 273.15, L = 0.0065;
    for (double h : {100.0, 1000.0, 5000.0, 9000.0, 14400.0}) {
        const double p =
            p_pad * std::pow(1.0 - L * h / T0, 9.80665 / (287.05 * L));
        EXPECT_NEAR(h,
                    baroAltitude(static_cast<float>(p),
                                 static_cast<float>(p_pad), 35.0f, 0.0065f),
                    0.02 * h / 100.0 + 0.5);
    }
}

// Hotter air is less dense, so the same pressure drop means more altitude.
TEST(BaroAltitudeTest, HotterPadGivesHigherAltitude) {
    const float cold = baroAltitude(50000.0f, 85600.0f, 5.9f, 0.0065f);
    const float hot = baroAltitude(50000.0f, 85600.0f, 35.0f, 0.0065f);
    EXPECT_GT(hot, cold);
}
} // namespace Common
