#ifndef DEVICE_RC_MAPPING_H
#define DEVICE_RC_MAPPING_H

// Ported verbatim from FlightControllerNanoV2 Receiver::to_anglemode / to_vxyz_mode.
// Input: raw iBUS channel values in microseconds.

#include "mathutils.hpp"
#include "shared_types.hpp"

inline PPMCommand to_anglemode(const PPMCommand &cmd) {
  // Convert controller input to desired angle in degrees
  PPMCommand out;
  // aux channel for flight mode selection
  out.C6 = cmd.C6;

  out.C2 = (-cmd.C2 + 1500.0f) / 1000.0f * 70.0f;
  out.C4 = (cmd.C4 - 1500.0f) / 1000.0f * 70.0f;
  out.C1 = (cmd.C1 - 1500.0f) / 1000.0f * 70.0f;

  // Throttle in 0 -- 1
  out.C3 = (cmd.C3 - 1000.0f) / 1000.0f;
  out.C3 = constrain(out.C3, 0.0f, 1.0f);

  out.C2 = constrain(out.C2, -35.0f, 35.0f); // pitch (deg)
  out.C4 = constrain(out.C4, -35.0f, 35.0f); // roll (deg)
  out.C1 = constrain(out.C1, -35.0f, 35.0f); // yaw rate (deg/s)

  out.C5 = (cmd.C5 - 1000.0f) / 1000.0f * 180.0f;
  out.C5 = constrain(out.C5, 0.0f, 180.0f);
  return out;
}

inline PPMCommand to_vxyz_mode(const PPMCommand &cmd) {
  PPMCommand out;
  out.C6 = cmd.C6;
  out.C2 = (cmd.C2 - 1500.0f) / 1000.0f * 6.0f;
  out.C4 = (cmd.C4 - 1500.0f) / 1000.0f * 6.0f;
  out.C1 = (cmd.C1 - 1500.0f) / 1000.0f * 70; // -35 -> 35

  // Negative sign due to up = negative z
  out.C3 = -(cmd.C3 - 1500.0f) / 1000.0f * 2;
  out.C3 = constrain(out.C3, -1.0f, 1.0f); // vz (m/s)

  out.C2 = constrain(out.C2, -6.0f, 6.0f);   // vx
  out.C4 = constrain(out.C4, -6.0f, 6.0f);   // vy
  out.C1 = constrain(out.C1, -35.0f, 35.0f); // yaw rate (deg/s)

  out.C5 = (cmd.C5 - 1000.0f) / 1000.0f * 180.0f;
  out.C5 = constrain(out.C5, 0.0f, 180.0f);
  return out;
}

#endif
