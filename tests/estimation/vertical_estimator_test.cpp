#include "vertical_estimator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <gtest/gtest.h>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace Common {
namespace {

// Must match cfg in kalman_pantheon.m
constexpr float R_ICM = 1.0f;
constexpr float R_BMI = 1.0f;
constexpr float R_BMP = 9.0f;
constexpr float R_MS = 9.0f;

struct Vectors {
    std::map<std::string, std::vector<double>> col;
    size_t rows = 0;
    const std::vector<double>& operator[](const std::string& name) const {
        return col.at(name);
    }
};

Vectors loadVectors(const std::string& path) {
    Vectors v;
    std::ifstream file(path);
    if (!file)
        return v;
    // Files written on Windows end lines with \r\n and may start with a BOM
    auto clean = [](std::string& s) {
        if (!s.empty() && s.back() == '\r')
            s.pop_back();
    };
    std::string line;
    std::getline(file, line);
    clean(line);
    if (line.rfind("\xEF\xBB\xBF", 0) == 0)
        line.erase(0, 3);
    std::vector<std::string> names;
    {
        std::stringstream ss(line);
        std::string name;
        while (std::getline(ss, name, ','))
            names.push_back(name);
    }
    while (std::getline(file, line)) {
        clean(line);
        if (line.empty())
            continue;
        std::stringstream ss(line);
        std::string cell;
        for (const auto& name : names) {
            std::getline(ss, cell, ',');
            v.col[name].push_back(std::stod(cell));
        }
        v.rows++;
    }
    return v;
}

} // namespace

TEST(VerticalEstimatorTest, StartsAtRestOnThePad) {
    VerticalEstimator est;
    EXPECT_FLOAT_EQ(0.0f, est.altitude());
    EXPECT_FLOAT_EQ(0.0f, est.velocity());
    EXPECT_FLOAT_EQ(0.0f, est.acceleration());
}

TEST(VerticalEstimatorTest, LearnsAccelBiasOnThePad) {
    VerticalEstimator est;
    const Quaternion level = {1.0f, 0.0f, 0.0f, 0.0f};
    const Vector3D reading = {0.0f, 0.0f, 9.81f + 0.2f}; // 0.2 m/s^2 offset
    for (int i = 0; i < 2000; i++) {
        est.predict(0.005f, true);
        est.updateAccel(reading, level, 1.0f);
        est.updatePad();
    }
    EXPECT_NEAR(0.2f, est.state(VerticalEstimator::B_ACC), 0.01f);
    EXPECT_NEAR(0.0f, est.altitude(), 0.01f);
}

TEST(VerticalEstimatorTest, RejectsBaroSpike) {
    VerticalEstimator est;
    const Quaternion level = {1.0f, 0.0f, 0.0f, 0.0f};
    const Vector3D still = {0.0f, 0.0f, 9.81f};
    std::array<bool, 2> used{};
    for (int i = 0; i < 2000; i++) {
        est.predict(0.005f, true);
        est.updateAccel(still, level, 1.0f);
        est.updatePad();
        std::array<BaroSample, 2> s = {{{true, 0.0f, 9.0f}, {true, 0.0f, 9.0f}}};
        est.updateBaros(s, used);
    }
    std::array<BaroSample, 2> spike = {{{true, 100.0f, 9.0f}, {false, 0.0f, 9.0f}}};
    est.predict(0.005f, true);
    est.updateBaros(spike, used);
    EXPECT_FALSE(used[0]);
}

// Replays the MATLAB run (kalman_pantheon.m, single precision) and compares.
TEST(VerticalEstimatorTest, MatchesMatlabVectors) {
    const Vectors v = loadVectors(ESTIMATOR_VECTORS_CSV);
    ASSERT_GT(v.rows, 1u) << "could not read " << ESTIMATOR_VECTORS_CSV;

    const auto &t = v["t"], &on_pad = v["on_pad"], &h_ref = v["h"];
    VerticalEstimator est;

    std::vector<float> h(v.rows, 0.0f);
    std::vector<size_t> mismatches;

    for (size_t i = 1; i < v.rows; i++) {
        const float dt = static_cast<float>(t[i] - t[i - 1]);
        est.predict(dt, on_pad[i] != 0.0);

        const Quaternion q = {
            static_cast<float>(v["qw"][i]), static_cast<float>(v["qx"][i]),
            static_cast<float>(v["qy"][i]), static_cast<float>(v["qz"][i])};
        if (v["icm_new"][i] != 0.0)
            est.updateAccel({static_cast<float>(v["icm_x"][i]),
                             static_cast<float>(v["icm_y"][i]),
                             static_cast<float>(v["icm_z"][i])},
                            q, R_ICM);
        if (v["bmi_new"][i] != 0.0)
            est.updateAccel({static_cast<float>(v["bmi_x"][i]),
                             static_cast<float>(v["bmi_y"][i]),
                             static_cast<float>(v["bmi_z"][i])},
                            q, R_BMI);
        if (on_pad[i] != 0.0)
            est.updatePad();

        const std::array<BaroSample, 2> baros = {{
            {v["bmp_new"][i] != 0.0, static_cast<float>(v["bmp_alt"][i]),
             R_BMP},
            {v["ms_new"][i] != 0.0, static_cast<float>(v["ms_alt"][i]), R_MS},
        }};
        std::array<bool, 2> used{};
        const bool transonic = est.updateBaros(baros, used);

        if (transonic != (v["transonic"][i] != 0.0) ||
            used[0] != (v["bmp_used"][i] != 0.0) ||
            used[1] != (v["ms_used"][i] != 0.0))
            mismatches.push_back(i);

        h[i] = est.altitude();
    }

    // 1. Gate decisions: a step either way at a threshold is expected.
    EXPECT_LE(mismatches.size(), 5u);

    // 2. Altitude away from any decision mismatch (+/- 1 s).
    constexpr size_t WINDOW = 200;
    double worst = 0.0;
    size_t worst_i = 0;
    for (size_t i = 1; i < v.rows; i++) {
        const bool near_mismatch =
            std::any_of(mismatches.begin(), mismatches.end(), [&](size_t m) {
                return (i > m ? i - m : m - i) <= WINDOW;
            });
        if (near_mismatch)
            continue;
        const double d = std::fabs(h[i] - h_ref[i]);
        if (d > worst) {
            worst = d;
            worst_i = i;
        }
    }
    EXPECT_LT(worst, 1.0) << "at t = " << t[worst_i] << " s";

    // 3. Apogee.
    const size_t apo =
        std::max_element(h_ref.begin(), h_ref.end()) - h_ref.begin();
    EXPECT_NEAR(h_ref[apo], h[apo], 1e-5 * std::fabs(h_ref[apo]) + 0.05)
        << "apogee at t = " << t[apo];

    std::cout << "[ estimator ] rows " << v.rows << ", gate mismatches "
              << mismatches.size() << ", worst altitude diff " << worst
              << " m at t = " << t[worst_i] << " s, apogee diff "
              << h[apo] - h_ref[apo] << " m\n";
}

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
