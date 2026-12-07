#ifndef CONFIG 
#define CONFIG

#define DEBUG 1
#include "fc_math.hpp"

// Configurations 

constexpr int LOOP_HZ = 300;

constexpr int PERIOD_US = 1000000UL / LOOP_HZ;
constexpr float DT = 1.0/LOOP_HZ;

constexpr int LOG_RATE_HZ = 30;
constexpr int PERIOD_LOG_US = 1000000UL / LOG_RATE_HZ;

constexpr Vec3 R_G_TO_FLOW = {-0.065f, -0.004f, 0.02f};  // drone COM to sensor 
constexpr Vec3 R_G_TO_IMU = {0.0f, 0.01f, -0.003f};

// Constants

constexpr Vec3 GRAVITY_EARTH {0.0f, 0.0f, 9.81f};

constexpr float G_EARTH_MPS2 = 9.81f;

#define MW_BETA 0.08f


#endif