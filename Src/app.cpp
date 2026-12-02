#include "app.h"
#include "abstract_drivers.hpp"
#include "config.hpp"
#include "eskf.hpp"
#include "fc_math.hpp"
#include "icm42688.hpp"
#include "imu.hpp"
#include "logging.hpp"
#include "logging/usb_serial.hpp"
#include "main.h"
#include "masterclock.h"
#include "mathutils.hpp"
#include "motor_device.hpp"
#include "motors.hpp"
#include "mtf02.hpp"
#include "optical_flow.hpp"
#include "pid.hpp"
#include "rc_mapping.hpp"
#include "receiver.hpp"
#include "shared_types.hpp"
#include "statemachine.hpp"

// Set once the driver is constructed; ISRs ignore events until then.
ICM42688 *imu_driver_p = nullptr;
extern ImuSpiHw imu_hw; // defined in board.cpp

MTF02 *flow_driver_p = nullptr;
extern OpticalFlowHw flow_hw;

PPMReceiver *radio_p = nullptr;
extern volatile uint32_t radio_uart_errors; // DEBUG, board.cpp
static uint32_t dbg_max_frame_gap_us = 0; // DEBUG
static uint32_t dbg_max_pass_us = 0;      // DEBUG

// PROFILE: per-window busy time and worst case of each stage (us).
struct ProfStage {
  uint32_t sum = 0, max = 0, n = 0;
  void add(uint32_t dt) { sum += dt; n++; if (dt > max) max = dt; }
};
static ProfStage prof_prop, prof_flow, prof_ctrl;
extern ReceiverHw radio_hw;

// Flight logic ported from FlightControllerNanoV2 (main.cpp / main.h).
static ESKF eskf;
static StateMachine statemachine;
static AttiStabilizer atti_stabilizer;
static VelStabilizer vxy_stabilizer;
static VzStabilizer vz_stabilizer;
static PositionHoldController pos_hold_controller;
static AltHoldController alt_hold_controller;

static void reset_flight_controllers() {
  atti_stabilizer.reset();
  vxy_stabilizer.reset();
  vz_stabilizer.reset();
}

static EulerAngle compute_angle_target_from_cmd(const PPMCommand &rpy_cmd,
                                                const PPMCommand &vxy_cmd) {
  Vec3 v_world = eskf.nominal.v;
  EulerAngle e = quaternionToEuler(eskf.nominal.q);
  float cy = cosf(e.yaw);
  float sy = sinf(e.yaw);

  // convert to v1 frame for control
  Vec3 v_v1{cy * v_world.x + sy * v_world.y, -sy * v_world.x + cy * v_world.y,
            v_world.z};

  Vec3 vec_vxy_cmd{vxy_cmd.C2, vxy_cmd.C4, 0.0f};
  Vec3 vxy_error{vxy_cmd.C2 - v_v1.x, vxy_cmd.C4 - v_v1.y, 0.0f};

  EulerAngle angle_target_vel = vxy_stabilizer.vxy_error_to_angle_target(
      vec_vxy_cmd, vxy_error, vxy_cmd.C1);

  EulerAngle angle_target_stick{rpy_cmd.C1 * 0.5f, rpy_cmd.C2 * 0.5f,
                                rpy_cmd.C4};

  float authority = vxy_stabilizer.velHoldAuthorityFromHeight(
      -eskf.nominal.p.z - eskf.h_terrain);

  EulerAngle angle_target;
  angle_target.yaw = angle_target_vel.yaw;
  angle_target.pitch = angle_target_vel.pitch * authority +
                       angle_target_stick.pitch * (1 - authority);
  angle_target.roll = angle_target_vel.roll * authority +
                      angle_target_stick.roll * (1 - authority);
  return angle_target;
}

void app(void) {
  // Constructed here (not at file scope) so they run after HAL_Init,
  // clock config and MX_*_Init. Static so they outlive app's stack frame.
  static ICM42688 imu_driver(imu_hw);
  imu_driver_p = &imu_driver;
  static ImuDevice imu(imu_driver); // calibrate() needs the ISRs running

  static MTF02 flow_driver(flow_hw);
  flow_driver_p = &flow_driver;
  static OpticalFlow flow(flow_driver);
  flow.setup();

  static PPMReceiver radio(radio_hw);
  radio.setup();
  radio_p = &radio;

  // motors beep after everything looks ok
  static Motors motors;
  static MotorDevice motor_device(motors);
  motor_device.write(0.0f, 0.0f, 0.0f, 0.0f);

  ImuData imu_data{};
  imu.refresh();
  while (!imu.read(imu_data))
    ;
  eskf.setup(imu_data.accel);

  PPMCommand cmd_raw{};
  PPMCommand rpy_cmd{};        // angle-mode mapping (throttle 0..1)
  PPMCommand pilot_vxyz_cmd{}; // velocity-mode mapping

  // Safety lock: start the loop only after a valid frame with throttle low.
  bool setup_lock = true;
  do {
    bool valid_frame = false;
    while (radio.read(cmd_raw))
      valid_frame = true;
    if (valid_frame) {
      rpy_cmd = to_anglemode(cmd_raw);
      pilot_vxyz_cmd = to_vxyz_mode(cmd_raw);
      setup_lock = cmd_raw.C3 > 1050.0f;
    }
  } while (setup_lock);

  // Drop the IMU samples that piled up while waiting.
  imu.refresh();
  MTF02Data flow_data{};
  uint32_t last_control = micros();
  ImuData imu_sum{};
  uint32_t imu_count = 0;

  while (1) {
    // DEBUG: longest single pass through the loop
    static uint32_t pass_start = micros();
    uint32_t pass_now = micros();
    if (pass_now - pass_start > dbg_max_pass_us) dbg_max_pass_us = pass_now - pass_start;
    pass_start = pass_now;

    // ---- Drain DMA ring buffers every pass (do not rate-limit) ----

    // IMU: accumulate every sample; averaged and propagated once per control
    // tick so the ESKF state buffer keeps its 100 ms span (sized by LOOP_HZ).
    ImuData sample;
    while (imu.read(sample)) {
      imu_sum.accel += sample.accel;
      imu_sum.gyro += sample.gyro;
      imu_sum.timestamp = sample.timestamp; // newest
      imu_count++;
    }

    // Receiver: keep only the newest frame.
    bool new_cmd = false;
    while (radio.read(cmd_raw)) {
      new_cmd = true;
      // DEBUG: largest gap between consecutive frames (ISR timestamps)
      static uint32_t prev_frame_ts = cmd_raw.timestamp;
      uint32_t gap = cmd_raw.timestamp - prev_frame_ts;
      if (gap > dbg_max_frame_gap_us) dbg_max_frame_gap_us = gap;
      prev_frame_ts = cmd_raw.timestamp;
    }
    if (new_cmd) {
      // IMPORTANT: forgetting this will cause drone to fly away
      rpy_cmd = to_anglemode(cmd_raw);
      pilot_vxyz_cmd = to_vxyz_mode(cmd_raw);
    }

    // ---- Control at fixed LOOP_HZ (PIDs assume constant DT) ----
    uint32_t now = micros();
    if (now - last_control < PERIOD_US) {
      continue;
    }
    // Fixed-step schedule: a late tick is followed by an early one, so the
    // average rate stays at LOOP_HZ. Resync if more than one tick behind.
    last_control += PERIOD_US;
    if (now - last_control > PERIOD_US) last_control = now;

    // PROFILE: once per second, report budget and reset the window.
    // PROF_MAX: worst single call (us).  PROF_LOAD: busy % of 1 s,
    // calls/s of propagate and flow correction.
    static uint32_t prof_window_start = now;
    if (now - prof_window_start >= 1000000) {
      logging::log(Vec3{(float)prof_prop.max, (float)prof_flow.max,
                        (float)prof_ctrl.max},
                   "PROF_MAX prop/flow/ctrl us");
      float busy = (prof_prop.sum + prof_flow.sum + prof_ctrl.sum) * 1e-4f;
      logging::log(EulerAngle{busy, (float)prof_prop.n, (float)prof_flow.n},
                   "PROF_LOAD cpu%/prop_n/flow_n (yaw/pitch/roll)");
      prof_prop = prof_flow = prof_ctrl = ProfStage{};
      prof_window_start = now;
    }
    if (imu_count > 0) {
      const uint32_t t0 = micros(); // PROFILE
      const float inv = 1.0f / imu_count;
      imu_data.accel = imu_sum.accel * inv;
      imu_data.gyro = imu_sum.gyro * inv;
      imu_data.timestamp = imu_sum.timestamp;
      eskf.propagate(imu_data);
      prof_prop.add(micros() - t0);
      imu_sum = ImuData{};
      imu_count = 0;
    }

    const uint32_t t_ctrl0 = micros(); // PROFILE: control step after propagate

    // Failsafe: no valid frame recently -> throttle cut (state machine disarms).
    constexpr uint32_t RC_TIMEOUT_US = 200000;
    if (now - cmd_raw.timestamp > RC_TIMEOUT_US) {
      rpy_cmd.C3 = 0.0f;
    }

    // Start from the latest pilot intent each loop; hold controllers modify
    // a working copy.
    PPMCommand control_vxyz_cmd = pilot_vxyz_cmd;

    EulerAngle e = quaternionToEuler(eskf.nominal.q);
    float cy = cosf(e.yaw);
    float sy = sinf(e.yaw);

    // state machine uses rpy cmd for thrust 0-1
    statemachine.update(rpy_cmd, eskf.nominal, eskf.h_terrain, new_cmd);

    FlightState flightstate = statemachine.get_flightstate();

    // DEBUG: report cause on every transition into DISARMED.
    // x = ms since last RC frame (>200 = failsafe), y = raw throttle us,
    // z = receiver UART error count.
    static FlightState prev_state = DISARMED;
    if (flightstate == DISARMED && prev_state != DISARMED) {
      logging::log(Vec3{(now - cmd_raw.timestamp) * 1e-3f, cmd_raw.C3,
                        (float)radio_uart_errors},
                   "DISARM age_ms/thr_us/uart_err");
      // yaw = max gap between RC frames (ms), pitch = max loop pass (ms),
      // roll = RC ring buffer drops.
      logging::log(EulerAngle{dbg_max_frame_gap_us * 1e-3f,
                              dbg_max_pass_us * 1e-3f, (float)radio.ring_drops()},
                   "DISARM2 gap_ms/pass_ms/ring_drops(yaw/pitch/roll)");
    }
    prev_state = flightstate;

    const bool motors_allowed = statemachine.is_motors_allowed();
    const bool ground_state = statemachine.is_ground_state();
    const bool manual_attitude = statemachine.is_manual_attitude();
    const bool manual_throttle = statemachine.is_manual_throttle();
    const bool use_vz_control = statemachine.use_vz_control();

    if (flightstate == DISARMED) {
      eskf.reset_zero_vxy(0.01f);
      reset_flight_controllers();
    }

    if (ground_state) {
      // no position or alt hold when on ground
      pos_hold_controller.active = false;
      pos_hold_controller.target = eskf.nominal.p;
      alt_hold_controller.active = false;
      alt_hold_controller.target = eskf.nominal.p.z;
    }

    // position holding
    if (fabsf(pilot_vxyz_cmd.C2) <= 0.1f && fabsf(pilot_vxyz_cmd.C4) <= 0.1f &&
        !manual_attitude && flightstate == AIRBORNE) {
      if (!pos_hold_controller.active) {
        pos_hold_controller.active = true;
        pos_hold_controller.target = eskf.nominal.p;
      }

      Vec3 pos_error = pos_hold_controller.target - eskf.nominal.p;
      Vec3 pos_error_v1{cy * pos_error.x + sy * pos_error.y,
                        -sy * pos_error.x + cy * pos_error.y, 0.0f};

      Vec3 vcmd_v1 = pos_hold_controller.vel_from_pos_error(pos_error_v1);
      control_vxyz_cmd.C2 = vcmd_v1.x;
      control_vxyz_cmd.C4 = vcmd_v1.y;
    } else {
      pos_hold_controller.active = false;
    }

    // alt holding
    if (fabsf(pilot_vxyz_cmd.C3) <= 0.1f && flightstate == AIRBORNE &&
        use_vz_control) {
      if (!alt_hold_controller.active) {
        alt_hold_controller.active = true;
        alt_hold_controller.target = eskf.nominal.p.z;
      }
      control_vxyz_cmd.C3 = alt_hold_controller.vz_from_z_error(
          eskf.nominal.p.z - alt_hold_controller.target);
    } else {
      alt_hold_controller.active = false;
    }

    EulerAngle angle_target{};
    if (manual_attitude) {
      angle_target = EulerAngle{rpy_cmd.C1, rpy_cmd.C2, rpy_cmd.C4};
    } else {
      angle_target = compute_angle_target_from_cmd(rpy_cmd, control_vxyz_cmd);
    }

    MotorAdjust m_adjust = atti_stabilizer.compute_rpy_adjust(
        eskf.nominal.q, angle_target, imu_data.gyro);

    // throttle computation
    float throttle = 0.0f;
    if (manual_throttle) {
      throttle = rpy_cmd.C3;
    } else {
      // ESKF v.z is positive down.
      constexpr float HOVER_THRUST = 0.5f;
      float vz_cmd_down = control_vxyz_cmd.C3;
      if (flightstate == LANDING) {
        vz_cmd_down = 0.45f; // controlled descent near ground
      }
      float vz_error = vz_cmd_down - eskf.nominal.v.z;
      float thrust_adjust = vz_stabilizer.thrust_adjust_from_vz_error(vz_error);
      // Mind the sign: + caused fly away.
      throttle = constrain(HOVER_THRUST - thrust_adjust, 0.0f, 1.0f);
    }

    // output to motors
    if (motors_allowed && throttle > 0.1f) {
      motor_device.write(throttle, m_adjust.yaw, m_adjust.pitch,
                         m_adjust.roll);
    } else {
      motor_device.write(0.0f, 0.0f, 0.0f, 0.0f);
      reset_flight_controllers();
    }

    prof_ctrl.add(micros() - t_ctrl0); // PROFILE

    // Flow: correct right after the control step, in the slack before the
    // next tick, so the ~2 ms correction never delays a control tick.
    while (flow.read(flow_data)) {
      uint32_t t0 = micros(); // PROFILE
      eskf.correct_flow_and_range(flow_data);
      prof_flow.add(micros() - t0);
    }
  }
}
