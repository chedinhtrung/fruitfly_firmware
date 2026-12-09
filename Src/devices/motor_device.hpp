#ifndef DEVICE_MOTOR_H
#define DEVICE_MOTOR_H

#include "motors.hpp"
#include "config.hpp"
#include "shared_types.hpp"

class MotorDevice {
public:
    explicit MotorDevice(Motors &driver);

    void write(float throttle, float yaw_adjust, float pitch_adjust, float roll_adjust);

    /// used by geometric controller, mixes the motors according to f, Mx, My, Mz
    /// as in LeLeMc 2010
    void write(BLA::Matrix<4,1> fM);
private:
    Motors &driver_;
};

#endif