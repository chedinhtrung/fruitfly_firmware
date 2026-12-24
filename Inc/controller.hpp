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

struct SetPoint {
  Vec3 xd, vd, ad, b1d, dot_b1d;
  uint32_t timestamp;
};

/// geometric controller according to LeLeMc2010_quadrotor.pdf
class GeometricController {
public:
  /// returns f, Mx, My, Mz. Mixing is owned by MotorDevice class
  BLA::Matrix<4, 1> compute_forces_torques(const SetPoint &sp,
                                           const NominalState &state,
                                           const Vec3 &omega);

  Vec3 compute_torques();

private:
  // Tune in progress. Roll/pitch kr and all komega match what the
  // AttiStabilizer gains convert to, z matches AltHold + VzStabilizer P gains.
  static constexpr Vec3 kx = {1.2f, 1.2f, 5.5f};          // N per m
  static constexpr Vec3 kv = {1.2f, 1.2f, 2.2f};          // N per m/s
  static constexpr Vec3 kr = {0.30f, 0.25f, 0.05f};     // Nm per rad
  static constexpr Vec3 komega = {0.05f, 0.042f, 0.0125f}; // Nm per rad/s

  Vec3 ex;
  Vec3 ev;
  Vec3 er;
  Vec3 eomega;
  /// compute and cache the errors
  void compute_angular_errors(const Vec3 &ex_, const Vec3 &ev_, const Vec3 &b1d,
                              const Vec3 &ad, const NominalState &state,
                              const Vec3 &omega);
  
  void compute_linear_errors(const SetPoint &sp, const NominalState &state);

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

  static constexpr uint32_t PERIOD_US = 2000;
  static constexpr float DT = 1e-6f*PERIOD_US;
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

class AutoPilotController {};