#pragma once
#include "ElementStorage.h"
#include "eskf.hpp"
#include "fc_math.hpp"
#include "masterclock.h"
#include "pid.hpp"
#include "shared_types.hpp"
#include <cmath>

/*

A controller is too generic and different families
have different inputs, so they cant even inherit one base class.
This is a declaration of what each controller is only

*/

/// geometric controller according to LeLeMc2010_quadrotor.pdf
class GeometricController {
public:
  /// returns f, Mx, My, Mz. Mixing is owned by MotorDevice class
  BLA::Matrix<4, 1> compute_forces_torques(const SetPoint &sp,
                                           const NominalState &state,
                                           const Vec3 &omega);

  Vec3 compute_torques();

private:
  // Tune in progress. Relative to what the AttiStabilizer gains convert to:
  // roll/pitch kr about 120%, komega about 96%, yaw komega 100%. z matches
  // AltHold + VzStabilizer P gains.
  static constexpr Vec3 kx = {2.0f, 2.0f, 5.5f};          // N per m
  static constexpr Vec3 kv = {1.1f, 1.1f, 2.2f};          // N per m/s
  static constexpr Vec3 kr = {0.36f, 0.30f, 0.05f};      // Nm per rad
  static constexpr Vec3 komega = {0.048f, 0.041f, 0.0125f}; // Nm per rad/s

  // Rate damping lead, not in the paper: compensates motor lag
  static constexpr Vec3 kalpha = {0.00060f, 0.00051f, 0.0f}; // Nm per rad/s^2
  static constexpr float ALPHA_LPF_TAU_S = 0.0027f;          // ~60 Hz

  // Nm, same as the +-0.4 throttle limit in AttiStabilizer. More would push
  // motors to zero, which costs roll/pitch control and makes the drone climb.
  static constexpr float MAX_YAW_TORQUE = 0.025f;

  // least lift ever commanded, as a fraction of the drone weight
  static constexpr float MIN_LIFT_RATIO = 0.4f;

  Vec3 ex;
  Vec3 ev;
  Vec3 er;
  Vec3 eomega;

  // low-passed angular acceleration, from differentiated omega
  Vec3 alpha;
  Vec3 last_omega;
  uint32_t last_alpha_us = 0;
  void update_alpha(const Vec3 &omega);

  /// compute and cache the errors
  void compute_angular_errors(const Vec3 &ex_, const Vec3 &ev_, const Vec3 &b1d,
                              const Vec3 &dot_b1d,
                              const Vec3 &ad, const NominalState &state,
                              const Vec3 &omega);
  
  void compute_linear_errors(const SetPoint &sp, const NominalState &state);

  /// desired force from desired accel and computed errors, with minimum lift
  Vec3 desired_force(const Vec3 &ad) const;

  /// compute b3d from desired accel and computed errors
  Vec3 compute_b3d(const Vec3 &ad);
};

/*
An (auto)pilot controller holds a geometric controller
and decides what to feed the geometric controller
and contains scheduling at a set rate
*/

class PilotController {
private:
  Vec3 ref_pos;
  Vec3 ref_heading;

  bool in_poslock = false;
  bool has_ref = false; // ref_heading and ref_pos.z initialised
  uint32_t last_ts = micros();

  static constexpr uint32_t PERIOD_US = 4000;
  static constexpr float DT = 1e-6f*PERIOD_US;
  static constexpr float MAX_YAW_LEAD_RAD = 0.8f; // ref_heading ahead of nose
  static constexpr float VZ_DEADBAND = 0.2f;  // m/s
  static constexpr float MAX_Z_LEAD_M = 0.5f; // ref_pos.z stays this close

  GeometricController geo_ctrl;

  /// generate a set point from the pilot loiter cmd
  /// that the geometric controller understands
  SetPoint setpoint_from_cmd(const LoiterCmd &cmd, const NominalState &state);
  BLA::Matrix<4, 1> last_fM = {0,0,0,0};

public:

  // scheduled run of computing forces and torques
  BLA::Matrix<4, 1> compute_forces_torques(const LoiterCmd &cmd,
                                           const NominalState &state, const Vec3 &gyro);
  BLA::Matrix<4, 1> compute_forces_torques(const RPYCmd &cmd,
                                           const NominalState &state, const Vec3 &gyro);
  void reset() {
    in_poslock = false;
    has_ref = false;
  }
};

class AutoPilotController {
  private:
    bool in_poslock = false;
    GeometricController geo_ctrl;
    BLA::Matrix<4, 1> last_fM = {0,0,0,0};
    
  public:
  void reset() {
    in_poslock = false;
  }
  
  BLA::Matrix<4, 1> compute_forces_torques(const SetPoint &sp,
                                           const NominalState &state, const Vec3 &gyro);
};