/*
 * bmi088.h
 *
 *  Created on: Oct 26, 2025
 *      Author: Dhruv Shah
 */

#ifndef SENSORS_BMI088_H
#define SENSORS_BMI088_H

#include "bmi08_defs.h"
#include "sensor.h"

#include <cassert>

namespace Common {
class BMI088 final : public Sensor {
public:
    struct BMI088_INTF {
        Protocol& protocol;
        bool isAccel;
    };

private:
    struct bmi08_dev dev;
    BMI088_INTF accel_intf;
    BMI088_INTF gyro_intf;

public:
    BMI088(Protocol& accel_, Protocol& gyro_) : accel_intf{accel_, true}, gyro_intf{gyro_, false} {
        assert(accel_.type() == ProtocolType::SPI);
        assert(gyro_.type() == ProtocolType::SPI);
    }
    bool init() override;
    bool read(Packet& packet) override;
};
} // namespace Common

#endif
