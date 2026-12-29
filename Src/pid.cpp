#include "pid.hpp"
#include "config.hpp"
#include "mathutils.hpp"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_def.h"

PID::PID(float p_term, float i_term, float d_term, float integral_limit,
         float derivative_limit) {
  P = p_term;
  I = i_term;
  D = d_term;
  I_LIM = fabsf(integral_limit);
  D_LIM = fabsf(derivative_limit);
}

float PID::calculate(float new_error, float DT) {
  const float pterm = P * new_error;

  // Trapezoidal integration
  last_iterm += I * 0.5 * (new_error + last_error) * DT;

  last_iterm = constrain(last_iterm, -I_LIM, I_LIM);

  const float dterm_raw = D * (new_error - last_error) / DT;

  float dterm = constrain(dterm_raw, -D_LIM, D_LIM);

  last_error = new_error;

  return pterm + dterm + last_iterm;
}

void PID::reset() {
  last_error = 0.0;
  last_iterm = 0.0;
}

// Computes normalized adjust to motor from body orientation q, euler target
// (deg), and gyro reading (rad) Euler target: roll and pitch are absolute
// angles, yaw is angle rate
MotorAdjust AttiStabilizer::compute_rpy_adjust(Quaternion q, EulerAngle target,
                                               Vec3 gyro) {
  if (last_timestamp == 0) {
    last_timestamp = HAL_GetTick();
    return last_;
  }
  if (HAL_GetTick() == last_timestamp) {
    return last_; // no time has passed, keep the last output
  }
  float DT = (float)(HAL_GetTick() - last_timestamp) * 1e-3f;
  last_timestamp = HAL_GetTick();

  EulerAngle e = quaternionToEuler(q);

  float pitch_error =
      target.pitch - (e.pitch * DEG_PER_RAD); // some sensor mount calibration
  float roll_error = target.roll - (e.roll * DEG_PER_RAD);

  float pitchrate_target, rollrate_target;

  // use nonlinear curve to calculate desired rates
  pitchrate_target = angle_error_to_angle_rate(pitch_error);

  rollrate_target = angle_error_to_angle_rate(roll_error);

  float yawrate_target = 2.8 * target.yaw;

  EulerAngle euler_rate_target;
  euler_rate_target.pitch = pitchrate_target;
  euler_rate_target.roll = rollrate_target;
  euler_rate_target.yaw = yawrate_target;

  // convert to desired body rate

  Vec3 body_rate_target = eulerRatesToBodyRates(e, euler_rate_target);

  // feed the error to pid
  float pitchadjust =
      y_rate_pid.calculate(body_rate_target.y - gyro.y * DEG_PER_RAD, DT);
  float rolladjust =
      x_rate_pid.calculate(body_rate_target.x - gyro.x * DEG_PER_RAD, DT);
  float yawadjust =
      z_rate_pid.calculate(body_rate_target.z - gyro.z * DEG_PER_RAD, DT);

  return MotorAdjust{.yaw = constrain(yawadjust, -0.4f, 0.4f),
                     .pitch = constrain(pitchadjust, -0.4f, 0.4f),
                     .roll = constrain(rolladjust, -0.4f, 0.4f)};
}

void AttiStabilizer::reset() {
  x_rate_pid.reset();
  y_rate_pid.reset();
  z_rate_pid.reset();
  last_timestamp = 0;
}

void VelStabilizer::reset() {
  vx_pid_l1.reset();
  vy_pid_l1.reset();
  vx_pid_l2.reset();
  vy_pid_l2.reset();
}
