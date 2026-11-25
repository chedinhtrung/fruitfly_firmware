#ifndef MOTORS_H
#define MOTORS_H

#define MIN_PW_US 125
#define MAX_PW_US 250

// TODO: compute these instead of hard setting
// Because changing PWM pin config will change these values
#define MOTOR_CCR_MAX 5250 // 250us pulse
#define MOTOR_CCR_MIN 2625 // 125us pulse

#include "main.h"

#define FL TIM8->CCR1
#define BR TIM8->CCR2
#define FR TIM8->CCR3
#define BL TIM8->CCR4

/// thrust per motor, between 0 and 1
struct MotorThrust {
  float fl;
  float fr;
  float bl;
  float br;
};

class Motors {
public:
  Motors();
  inline void set_motor(MotorThrust cmd) {
    FL = thrust_to_ccr(cmd.fl);
    FR = thrust_to_ccr(cmd.fr);
    BL = thrust_to_ccr(cmd.bl);
    BR = thrust_to_ccr(cmd.br);
  }

private:
  inline int16_t thrust_to_ccr(float thrust) {
    if (thrust >= 1) {
      thrust = 1.0f;
    } else if (thrust < 0) {
      thrust = 0.0f;
    }
    return MOTOR_CCR_MIN + int(thrust * (MOTOR_CCR_MAX - MOTOR_CCR_MIN));
  }
};

#endif