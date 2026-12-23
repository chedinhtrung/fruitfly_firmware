#pragma once
#include "ElementStorage.h"
#include "eskf.hpp"
#include "fc_math.hpp"
#include "pid.hpp"
#include "shared_types.hpp"
#include <cmath>

/*

A controller is too generic and different families
have different inputs, so they cant even inherit one base class.
This is a declaration of what each controller is only

*/

struct SetPoint {
  Vec3 xd, vd, ad, b1d, dot_b1d;
  uint32_t timestamp;
};

class GeometricController {
public:
  /// returns f, Mx, My, Mz. Mixing is owned by MotorDevice class
  BLA::Matrix<4,1> compute_forces_torques(const SetPoint &sp,
                                    const NominalState &state,
                                    const Vec3 &omega);

private:
  static constexpr Vec3 kx = {};
  static constexpr Vec3 kv = {};
  static constexpr Vec3 kr = {};
  static constexpr Vec3 komega = {};

  Vec3 x_last;
  Vec3 v_last;

  Vec3 ex;
  Vec3 ev;
  Vec3 er;
  Vec3 eomega;
  /// compute and cache the errors
  void compute_errors(const SetPoint &sp, const NominalState &state, const Vec3 &omega);

  /// compute b3d from desired accel and computed errors
  Vec3 compute_b3d(const Vec3 &ad);
};

/*
A trajectory generator is anything that generates set point based on current state
*/

class PilotTrajectoryGenerator 
{
  private: 
    
  public:
    SetPoint setpoint_from_cmd(const PPMCommand &vxyz_cmd, const NominalState &state);
};

class AutoPilotTrajectoryGenerator {

};