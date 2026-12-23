#include "ElementStorage.h"
#include "config.hpp"
#include "controller.hpp"
#include "fc_math.hpp"
#include "mathutils.hpp"
#include "pid.hpp"
#include "shared_types.hpp"
#include "stm32f4xx_hal_tim.h"

BLA::Matrix<4, 1, float> GeometricController::compute_forces_torques(
    const SetPoint &sp, const NominalState &state, const Vec3 &omega) {
  const Vec3 &ad = sp.ad;
  compute_errors(sp, state, omega);
  Vec3 mge3 = GRAVITY_EARTH * M;
  BLA::Matrix<3, 3, float> R = quatToRotMat(state.q);
  Vec3 Re3(R.Submatrix<3, 1>(0, 2));
  float f = dot(-(-kx * ex - kv * ev - mge3 + ad * M), Re3);
  Vec3 M = -kr * er - komega * eomega +
           cross(omega, (J * omega)); // no Omega_d term for now

  return BLA::Matrix<4, 1, float>{f, M.x, M.y, M.z};
}

void GeometricController::compute_errors(const SetPoint &sp,
                                         const NominalState &state,
                                         const Vec3 &omega) {
  const Vec3 &xd = sp.xd;
  const Vec3 &vd = sp.vd;
  const Vec3 &ad = sp.ad;
  const Vec3 &b1d = sp.b1d;
  
  ex = state.p - xd;
  ev = state.v - vd;

  BLA::Matrix<3, 3> R = quatToRotMat(state.q); // body -> earth
  Vec3 b3d = compute_b3d(ad);
  Vec3 b2d = normalize(cross(b3d, b1d));
  Vec3 b1dp = cross(b2d, b3d);
  BLA::Matrix<3, 3> Rd{b1dp.x, b2d.x,  b3d.x, b1dp.y, b2d.y,
                       b3d.y,  b1dp.z, b2d.z, b3d.z};

  er = vee((~Rd * R - ~R * Rd)) * 0.5f;
  eomega = omega; // no Omega_d for now
}

Vec3 GeometricController::compute_b3d(const Vec3 &ad) {
  Vec3 mge3 = GRAVITY_EARTH * M;
  Vec3 b3d = -kx * ex - kv * ev - mge3 + ad * M;

  // TODO: gating: cannot command free fall

  b3d = normalize(b3d);

  // gating: does not allow tilting away too much from z (max 45 degrees)
  if (b3d.z < 0.707) {
    b3d.z = sqrtf(b3d.x * b3d.x + b3d.y * b3d.y);
  }
  b3d = normalize(b3d);
  return b3d;
}