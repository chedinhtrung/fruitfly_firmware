#include "motor_device.hpp"
#include "shared_types.hpp"

MotorDevice::MotorDevice(Motors &driver) : driver_(driver) {}

void MotorDevice::write(float throttle, float yaw_adjust, float pitch_adjust, float roll_adjust) {
    MotorThrust cmd;
    cmd.fl = throttle + pitch_adjust + roll_adjust + yaw_adjust;
    cmd.fr = throttle + pitch_adjust - roll_adjust - yaw_adjust;
    cmd.bl = throttle - pitch_adjust + roll_adjust - yaw_adjust;
    cmd.br = throttle - pitch_adjust - roll_adjust + yaw_adjust;
    driver_.set_motor(cmd);
}
