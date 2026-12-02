#ifndef DEVICE_MOTOR_H
#define DEVICE_MOTOR_H

#include "motors.hpp"
#include "shared_types.hpp"

class MotorDevice {
public:
    explicit MotorDevice(Motors &driver);

    void write(float throttle, float yaw_adjust, float pitch_adjust, float roll_adjust);

private:
    Motors &driver_;
};

#endif