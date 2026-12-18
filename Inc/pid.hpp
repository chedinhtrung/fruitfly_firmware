#ifndef PID_H
#define PID_H

#include "fc_math.hpp"
#include "mathutils.hpp"
#include "logging.hpp"
#include "masterclock.h"
#include "stm32f4xx_hal.h"
#include <stdint.h>

struct MotorAdjust
{
    float yaw = 0.0f;
    float pitch = 0.0f;
    float roll = 0.0f;
};

class PID
{
public:
    PID() = default;
    PID(float p_term, float i_term, float d_term, float i_lim = 0.1f, float d_lim = 0.12f);

    float calculate(float new_error, float DT);
    void reset();

private:
    float P = 0.0;
    float I = 0.0;
    float D = 0.0;
    float I_LIM = 0.1f;
    float D_LIM = 0.12f;

    float last_error = 0.0;
    float last_iterm = 0.0;
};

class AttiStabilizer
{
    // Double loop stabilizer, inner = rate, outer = angle.
private:
    uint32_t last_timestamp = 0;
    MotorAdjust last_ = {};

public:
    PID y_rate_pid = PID(0.0015f, 1e-4f, 1.8e-5f, 0.15f, 0.12f);
    PID x_rate_pid = PID(0.0015f, 1e-4f, 1.8e-5f, 0.15f, 0.12f);
    PID z_rate_pid = PID(0.0035f, 1e-3f, 0.0f, 0.15f, 0.12f);

    MotorAdjust compute_rpy_adjust(Quaternion q, EulerAngle target, Vec3 gyro);
    void reset();

    inline float angle_error_to_angle_rate(float angle)
    {
        
        constexpr float mult = 6.0f;
        float rate = angle * mult;

        constexpr float MAX_RATE_DPS = 150.0f;
        return constrain(rate, -MAX_RATE_DPS, MAX_RATE_DPS);
    }
};

class VelStabilizer
{
    // P = degrees of adjustment per m/s error
    // I = degrees of adjustment per m/s times 1s
    // D = degrees of adjustment per m/s per 1s

    PID vx_pid_l1 = PID(18.0f, 2.0f, 2e-1f, 4.0f, 2.0f);
    PID vy_pid_l1 = PID(18.0f, 2.0f, 2e-1f, 4.0f, 2.0f);

    PID vx_pid_l2 = PID(25.0f, 0.0f, 1e-1f, 4.0f, 5.0f);
    PID vy_pid_l2 = PID(25.0f, 0.0f, 1e-1f, 4.0f, 5.0f);

private:
    uint32_t last_timestamp = 0;
    EulerAngle last_ = {0};

public:
    inline float velHoldAuthorityFromHeight(float h_m)
    {
        // computes how much gain to adjust at different height
        constexpr float FULL_H = 4.0f;     // full authority below this
        constexpr float WEAK_H = 6.0f;     // weak authority above this
        constexpr float MIN_SCALE = 0.25f; // keep some damping

        if (h_m <= FULL_H)
            return 1.0f;
        if (h_m >= WEAK_H)
            return MIN_SCALE;

        float t = (h_m - FULL_H) / (WEAK_H - FULL_H);

        // Smoothstep, nicer than linear.
        t = t * t * (3.0f - 2.0f * t);

        return 1.0f + t * (MIN_SCALE - 1.0f);
    }

    inline float slewLimit(float target, float current, float max_rate_dps, float dt)
    {
        float max_step = max_rate_dps * dt;
        float delta = target - current;
        delta = constrain(delta, -max_step, max_step);
        return current + delta;
    }

    inline float applyDeadband(float value, float band)
    {
        const float abs_value = fabsf(value);
        if (abs_value <= band)
        {
            return 0.0f;
        }

        return copysignf(abs_value - band, value);
    }

    inline EulerAngle vxy_error_to_angle_target(Vec3 target_v, Vec3 v_error, float yawrate)
    {
        if (last_timestamp == 0)
        {
            last_timestamp = HAL_GetTick();
            return last_;
        }
        float DT = (float)(HAL_GetTick() - last_timestamp) * 1e-3f;
        last_timestamp = HAL_GetTick();
        constexpr float VEL_DEADBAND = 0.02f;
        constexpr float SWITCH_VEL = 0.20f;
        constexpr float MAX_ANGLE = 30.0f;

        // Blend factor: 0 = low-error PID, 1 = high-error PID
        float tx = constrain(fabsf(v_error.x) / SWITCH_VEL, 0.0f, 1.0f);
        tx = tx * tx * (3 - 2 * tx);
        float ty = constrain(fabsf(v_error.y) / SWITCH_VEL, 0.0f, 1.0f);
        ty = ty * ty * (3 - 2 * ty);

        float pitch_l1 = vx_pid_l1.calculate(v_error.x, DT);
        float pitch_l2 = vx_pid_l2.calculate(v_error.x, DT);

        float roll_l1 = vy_pid_l1.calculate(v_error.y, DT);
        float roll_l2 = vy_pid_l2.calculate(v_error.y, DT);

        float pitch_target = blend(pitch_l1, pitch_l2, tx);
        float roll_target = blend(roll_l1, roll_l2, ty);

        pitch_target = constrain(pitch_target, -MAX_ANGLE, MAX_ANGLE);
        roll_target = constrain(roll_target, -MAX_ANGLE, MAX_ANGLE);

        // feed forward term
        constexpr float FFWD_DEG_PER_MPS = 4.0f;
        float pitch_fwd = -target_v.x * FFWD_DEG_PER_MPS; // each m/s target needs about 2.5 degs to MAINTAIN due to drag
        float roll_fwd = target_v.y * FFWD_DEG_PER_MPS;

        float pitch_cmd = -pitch_target + pitch_fwd;
        float roll_cmd = roll_target + roll_fwd;

        return EulerAngle{
            yawrate,
            constrain(pitch_cmd, -MAX_ANGLE, MAX_ANGLE),
            constrain(roll_cmd, -MAX_ANGLE, MAX_ANGLE)};
    }
    void reset();
};

class VzStabilizer
{
private:
    PID vz_pid = PID(0.35, 6e-2f, 0.05f, 0.05f, 0.05f);
    uint32_t last_timestamp = 0;
    float last_ = 0;

public:
    inline float thrust_adjust_from_vz_error(float vz_error)
    {
        if (last_timestamp == 0)
        {
            last_timestamp = HAL_GetTick();
            return last_;
        }
        float DT = (float)(HAL_GetTick() - last_timestamp) * 1e-3f;
        last_timestamp = HAL_GetTick();

        float adj = vz_pid.calculate(vz_error, DT);
        adj = constrain(adj, -0.3f, 0.3f);
        return adj;
    }
    inline void reset() { vz_pid.reset(); }
};

class PositionHoldController
{
private:
    float MAX_V = 0.8f; // m/s
    // PID: m/s per m error
public:
    Vec3 target;
    bool active = false;
    inline Vec3 vel_from_pos_error(const Vec3 &pos_error)
    {
        constexpr float HIGH_P = 1.8f;
        constexpr float LOW_P = 1.0f;
        constexpr float EP_THRESHOLD = 0.09f;
        float ep = dot(pos_error, pos_error);

        float t = constrain(
            (ep - EP_THRESHOLD * 0.67f) /
                (EP_THRESHOLD * 0.66f),
            0.0f, 1.0f);

        // Smoothstep
        t = t * t * (3.0f - 2.0f * t);

        float mult = LOW_P + (HIGH_P - LOW_P) * t;

        Vec3 v_cmd = pos_error * mult;

        v_cmd.x = constrain(v_cmd.x, -MAX_V, MAX_V);
        v_cmd.y = constrain(v_cmd.y, -MAX_V, MAX_V);

        return v_cmd;
    }
};

class AltHoldController
{
private:
    float KP_POS = 1.0f; // m/s per m error
    float MAX_V = 1.0f;  // m/s

public:
    float target;
    bool active = false;
    inline float vz_from_z_error(const float z_error)
    {
        //debug::log(z_error);
        float vz_cmd = -2.5 * z_error;
        vz_cmd = constrain(vz_cmd, -MAX_V, MAX_V);
        return vz_cmd;
    }
};
#endif
