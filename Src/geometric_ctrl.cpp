#include "ElementStorage.h"
#include "config.hpp"
#include "controller.hpp"
#include "fc_math.hpp"
#include "masterclock.h"
#include "mathutils.hpp"
#include "pid.hpp"
#include "shared_types.hpp"
#include "stm32f4xx_hal_tim.h"

///
BLA::Matrix<4, 1, float> GeometricController::compute_forces_torques(
    const SetPoint &sp, const NominalState &state, const Vec3 &omega) {

  const Vec3 &ad = sp.ad;
  const Vec3 &b1d = sp.b1d;

  compute_linear_errors(sp, state);
  compute_angular_errors(ex, ev, b1d, sp.dot_b1d, ad, state, omega);
  update_alpha(omega);
  BLA::Matrix<3, 3, float> R = quatToRotMat(state.q);
  Vec3 Re3(R.Submatrix<3, 1>(0, 2));

  float f = dot(desired_force(ad), Re3);

  // introduced kalpha: angle rate damper
  Vec3 M = -kr * er - komega * eomega - kalpha * alpha +
           cross(omega, (J * omega)); // no Omega_d term for now
  M.z = constrain(M.z, -MAX_YAW_TORQUE, MAX_YAW_TORQUE);

  return BLA::Matrix<4, 1, float>{f, M.x, M.y, M.z};
}

void GeometricController::compute_linear_errors(const SetPoint &sp,
                                                const NominalState &state) {
  const Vec3 &xd = sp.xd;
  const Vec3 &vd = sp.vd;
  ex = state.p - xd;
  ev = state.v - vd;
}

/// compute angular errors from position error, velocity error, set accel,
/// desired heading, state and current angular rate
void GeometricController::compute_angular_errors(
    const Vec3 &ex_, const Vec3 &ev_, const Vec3 &b1d_, const Vec3 &dot_b1d_,
    const Vec3 &ad_, const NominalState &state, const Vec3 &omega) {
  BLA::Matrix<3, 3> R = quatToRotMat(state.q); // body -> earth
  Vec3 b3d = compute_b3d(ad_);
  Vec3 b2d = normalize(cross(b3d, b1d_));
  Vec3 b1dp = cross(b2d, b3d);
  BLA::Matrix<3, 3> Rd{b1dp.x, b2d.x,  b3d.x, b1dp.y, b2d.y,
                       b3d.y,  b1dp.z, b2d.z, b3d.z};

  er = vee((~Rd * R - ~R * Rd)) * 0.5f;
  // Desired yaw rate from b1d x dot_b1d, about earth z. The roll/pitch part of
  // Omega_d is still taken as zero.
  const Vec3 omega_d_earth{0.0f, 0.0f, cross(b1d_, dot_b1d_).z};
  eomega = omega - Vec3(~R * BLA::Matrix<3, 1>{omega_d_earth.x, omega_d_earth.y,
                                               omega_d_earth.z});
}

void GeometricController::update_alpha(const Vec3 &omega) {
  const uint32_t now = micros();
  const uint32_t dt_us = now - last_alpha_us;
  if (dt_us == 0) {
    return;
  }
  // first call, or loiter was not running: last_omega is stale
  if (dt_us > 20000) {
    alpha = Vec3{};
  } else {
    const float dt = dt_us * 1e-6f;
    const Vec3 raw = (omega - last_omega) * (1.0f / dt);
    alpha += (raw - alpha) * (dt / (dt + ALPHA_LPF_TAU_S));
  }
  last_omega = omega;
  last_alpha_us = now;
}

/// TODO: compute angular errors from rpy command

/// earth frame, z positive = lift
Vec3 GeometricController::desired_force(const Vec3 &ad) const {
  Vec3 mge3 = GRAVITY_EARTH * M;
  Vec3 force = -(-kx * ex - kv * ev - mge3 + ad * M);

  // Cannot command free fall: without lift, b3d has no up direction and the
  // motors have no thrust left to control attitude with.
  const float min_lift = MIN_LIFT_RATIO * mge3.z;
  if (force.z < min_lift) {
    force.z = min_lift;
  }
  return force;
}

Vec3 GeometricController::compute_b3d(const Vec3 &ad) {
  Vec3 b3d = normalize(desired_force(ad));

  // gating: does not allow tilting away too much from z (max 45 degrees)
  if (b3d.z < 0.707) {
    b3d.z = sqrtf(b3d.x * b3d.x + b3d.y * b3d.y);
  }
  b3d = normalize(b3d);
  return b3d;
}

SetPoint PilotController::setpoint_from_cmd(const LoiterCmd &cmd,
                                            const NominalState &state) {
  SetPoint sp;
  EulerAngle e = quaternionToEuler(state.q);
  e.pitch = 0;
  e.roll = 0;
  const Quaternion ry = eulerToQuaternion(e);

  // Desired heading: starts at the current yaw, rotate with yaw_rate
  if (!has_ref) {
    ref_heading = ry * Vec3{1.0f, 0.0f, 0.0f} * ry.T();
    ref_pos.z = state.p.z;
    has_ref = true;
  }
  if (fabsf(cmd.yaw_rate) > 1.0f) { // deg/s
    const float yaw_rate = cmd.yaw_rate * RAD_PER_DEG;
    const float dyaw = DT * yaw_rate;
    // stop the reference if the nose can't keep up, so it never laps the drone
    const Vec3 nose = ry * Vec3{1.0f, 0.0f, 0.0f} * ry.T();
    const float lead =
        atan2f(cross(nose, ref_heading).z, dot(nose, ref_heading));
    if (fabsf(lead) < MAX_YAW_LEAD_RAD || lead * dyaw < 0.0f) {
      const Quaternion dq = eulerToQuaternion(EulerAngle{dyaw, 0.0f, 0.0f});
      ref_heading = normalize(Vec3(dq * ref_heading * dq.T()));
    }
    sp.dot_b1d = cross(Vec3{0.0f, 0.0f, yaw_rate}, ref_heading);
  }
  sp.b1d = ref_heading;

  // Altitude reference is always held and only the vz stick moves it, so it
  // stays continuous when the xy lock engages or releases.
  // Subtracting the deadband avoids a step in vz at its edge.
  float vz = 0.0f;
  if (fabsf(cmd.v_heading.z) > VZ_DEADBAND) {
    vz = cmd.v_heading.z - copysignf(VZ_DEADBAND, cmd.v_heading.z);
    ref_pos.z += vz * DT;
  }
  ref_pos.z =
      constrain(ref_pos.z, state.p.z - MAX_Z_LEAD_M, state.p.z + MAX_Z_LEAD_M);

  // TODO: compute ad if needed
  sp.ad = Vec3{0.0f, 0.0f, 0.0f};

  // enter xy position lock if cmd vel small
  if (fabsf(cmd.v_heading.x) < 5e-2f && fabsf(cmd.v_heading.y) < 5e-2f) {
    if (!in_poslock) {
      ref_pos.x = state.p.x;
      ref_pos.y = state.p.y;
      in_poslock = true;
    }
    sp.vd = Vec3{0.0f, 0.0f, vz};
    sp.xd = ref_pos;
  } else {
    in_poslock = false;
    // must rotate velocity into world with yaw
    sp.vd = ry * Vec3{cmd.v_heading.x, cmd.v_heading.y, vz} * ry.T();
    sp.xd = state.p + sp.vd * DT;
    sp.xd.z = ref_pos.z;
  }
  return sp;
}

BLA::Matrix<4, 1> PilotController::compute_forces_torques(
    const LoiterCmd &cmd, const NominalState &state, const Vec3 &gyro) {
  if (micros() - last_ts < PERIOD_US) {
    return last_fM;
  }
  last_ts = micros();
  SetPoint sp = setpoint_from_cmd(cmd, state);
  last_fM = geo_ctrl.compute_forces_torques(sp, state, gyro);
  return last_fM;
}

BLA::Matrix<4, 1> AutoPilotController::compute_forces_torques(
  const SetPoint &sp, const NominalState &state, const Vec3 &gyro) {
  
  // TODO: lock position when no new trajectory point is received for too long
  last_fM = geo_ctrl.compute_forces_torques(sp, state, gyro);
  return last_fM;
}