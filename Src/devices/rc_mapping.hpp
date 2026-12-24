#ifndef DEVICE_RC_MAPPING_H
#define DEVICE_RC_MAPPING_H

// Scaling ported from FlightControllerNanoV2 Receiver::to_anglemode / to_vxyz_mode.
// Input: raw iBUS channel values in microseconds.
// Sticks: C1 = yaw, C2 = pitch / vx, C3 = throttle / vz, C4 = roll / vy.

#include "mathutils.hpp"
#include "shared_types.hpp"

inline RPYCmd to_rpy_cmd(const PPMCommand &cmd) {
  RPYCmd out;
  out.roll = (cmd.C4 - 1500.0f) / 1000.0f * 70.0f;
  out.pitch = (-cmd.C2 + 1500.0f) / 1000.0f * 70.0f;
  out.yaw_rate = (cmd.C1 - 1500.0f) / 1000.0f * 70.0f;
  out.throttle = (cmd.C3 - 1000.0f) / 1000.0f;

  out.roll = constrain(out.roll, -35.0f, 35.0f);
  out.pitch = constrain(out.pitch, -35.0f, 35.0f);
  out.yaw_rate = constrain(out.yaw_rate, -35.0f, 35.0f);
  out.throttle = constrain(out.throttle, 0.0f, 1.0f);
  return out;
}

inline LoiterCmd to_loiter_cmd(const PPMCommand &cmd) {
  LoiterCmd out;
  out.v_heading.x = (cmd.C2 - 1500.0f) / 1000.0f * 6.0f;
  out.v_heading.y = (cmd.C4 - 1500.0f) / 1000.0f * 6.0f;
  // Negative sign due to up = negative z
  out.v_heading.z = -(cmd.C3 - 1500.0f) / 1000.0f * 6.0f;
  out.yaw_rate = (cmd.C1 - 1500.0f) / 1000.0f * 196.0f;

  out.v_heading.x = constrain(out.v_heading.x, -6.0f, 6.0f);
  out.v_heading.y = constrain(out.v_heading.y, -6.0f, 6.0f);
  out.v_heading.z = constrain(out.v_heading.z, -1.5f, 3.0f);
  out.yaw_rate = constrain(out.yaw_rate, -98.0f, 98.0f);
  return out;
}

#endif
