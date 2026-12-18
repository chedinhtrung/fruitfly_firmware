#include "motor_device.hpp"
#include "mathutils.hpp"

MotorDevice::MotorDevice(Motors &driver) : driver_(driver) {}

void MotorDevice::write(float throttle, float yaw_adjust, float pitch_adjust, float roll_adjust) {
    MotorThrust cmd;
    cmd.fl = throttle + pitch_adjust + roll_adjust + yaw_adjust;
    cmd.fr = throttle + pitch_adjust - roll_adjust - yaw_adjust;
    cmd.bl = throttle - pitch_adjust + roll_adjust - yaw_adjust;
    cmd.br = throttle - pitch_adjust - roll_adjust + yaw_adjust;
    driver_.set_motor(cmd);
}

// set motor thrust, used by geometric controller
void MotorDevice::write(BLA::Matrix<4,1> fM){
  BLA::Matrix<4, 1, float> thrusts = F2W_Inv * fM; // in Newton

  // motor indexing is just a convention
  // motor cannot do negative thrusts
  driver_.set_motor(MotorThrust{
    constrain(thrusts(1) / MAX_THRUST, 0.0f,1.0f), 
    constrain(thrusts(0) / MAX_THRUST, 0.0f, 1.0f),
    constrain(thrusts(2) / MAX_THRUST,0.0f,1.0f), 
    constrain(thrusts(3) / MAX_THRUST,0.0f, 1.0f)
  });
}
