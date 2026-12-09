#ifndef CONFIG 
#define CONFIG

#include "BasicLinearAlgebra.h"
#define DEBUG 1
#include "fc_math.hpp"

// Configurations 

constexpr int LOOP_HZ = 300;

constexpr int PERIOD_US = 1000000UL / LOOP_HZ;
constexpr float DT = 1.0/LOOP_HZ;

constexpr int LOG_RATE_HZ = 30;
constexpr int PERIOD_LOG_US = 1000000UL / LOG_RATE_HZ;

constexpr Vec3 R_G_TO_FLOW = {-0.065f, -0.004f, 0.02f};  // drone COM to sensor 
constexpr Vec3 R_G_TO_IMU = {0.0f, 0.01f, -0.01f};

// Constants

constexpr Vec3 GRAVITY_EARTH {0.0f, 0.0f, 9.81f};

// multiply this with mass in kg to get J if drone weight (M) change
constexpr Vec3 J_per_kg {0.00223f, 0.00285f, 0.00449f}; // m²

constexpr float G_EARTH_MPS2 = 9.81f;
constexpr float M = 0.287; // kg

// inertia matrix, only diagonal
inline const Vec3 J = J_per_kg * M;

// prop center to x-axis line 
constexpr float dy = 0.094;

// prop center to y-axis line
constexpr float dx = 0.079;

// force-to-torque aerodynamic coeff, Nm per N
constexpr float CTF = 0.01;

// motor mixing matrix
inline const BLA::Matrix<4,4> F2W {
  1, 1, 1, 1,
  -dy, dy, dy, -dy,
  dx, dx, -dx, -dx, 
  -CTF, CTF, -CTF, CTF
};

inline const BLA::Matrix<4,4> F2W_Inv = BLA::Inverse(F2W);

constexpr float HOVER_THRUST_NORMED = 0.45f;

inline const float MAX_THRUST = M * G_EARTH_MPS2 / HOVER_THRUST_NORMED;

#define MW_BETA 0.08f

#endif