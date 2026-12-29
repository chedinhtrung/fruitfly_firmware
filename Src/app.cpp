#include "app.h"
#include "abstract_drivers.hpp"
#include "config.hpp"
#include "controller.hpp"
#include "eskf.hpp"
#include "fc_math.hpp"
#include "icm42688.hpp"
#include "imu.hpp"
#include "logging.hpp"
#include "logging/usb_serial.hpp"
#include "main.h"
#include "masterclock.h"
#include "mathutils.hpp"
#include "message_helpers.hpp"
#include "motor_device.hpp"
#include "motors.hpp"
#include "mtf02.hpp"
#include "optical_flow.hpp"
#include "pid.hpp"
#include "rc_mapping.hpp"
#include "receiver.hpp"
#include "rpi.hpp"
#include "shared_types.hpp"
#include "stateestimator.hpp"
#include "statemachine.hpp"

// Set once the driver is constructed; ISRs ignore events until then.
ICM42688 *imu_driver_p = nullptr;
extern ImuSpiHw imu_hw; // defined in board.cpp

MTF02 *flow_driver_p = nullptr;
extern OpticalFlowHw flow_hw;

PPMReceiver *radio_p = nullptr;
extern ReceiverHw radio_hw;

RPi *pi_p = nullptr;
extern RPiHw pi_hw;

// static: holds ~8 KB of sample buffers, keep it off the stack
static Stream<ImuData, 256> imu_stream;
static ImuDownsampler<4, 32> vio_imu;
static Stream<MTF02Data, 16> flow_stream;

// Flight logic ported from FlightControllerNanoV2 (main.cpp / main.h).
static ESKF eskf;
static StateMachine statemachine;

// upgrade to geometric controller instead of euler pid
static PilotController pilot_controller;
// fallback / takeoff attitude controller
static AttiStabilizer atti_controller;

static void reset_flight_controllers() {
  atti_controller.reset();
  pilot_controller.reset();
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

  static RPi pi(pi_hw);
  pi_p = &pi;
  pi.setup();

  ImuData imu_data{};
  imu.refresh();
  while (!imu.read(imu_data)) {
  }
  eskf.setup(imu_data.accel);

  static StateEstimator stateestimator(eskf, imu_stream, flow_stream);
  stateestimator.latest_state = eskf.nominal;

  PPMCommand cmd_raw{};
  RPYCmd rpy_cmd{};       // atti mode
  LoiterCmd loiter_cmd{}; // loiter mode

  // Safety lock: start the loop only after a valid frame with throttle low.
  bool setup_lock = true;
  do {
    bool valid_frame = false;
    while (radio.read(cmd_raw)) {
      valid_frame = true;
    }
    if (valid_frame) {
      rpy_cmd = to_rpy_cmd(cmd_raw);
      loiter_cmd = to_loiter_cmd(cmd_raw);
      setup_lock = cmd_raw.C3 > 1050.0f;
    }
  } while (setup_lock);

  // Drop the IMU samples that piled up while waiting.
  imu.refresh();

  while (1) {

    // feed sensors to the streams
    copy_to_stream(imu, imu_stream);
    copy_to_stream(flow, flow_stream);

    // state estimator feeds eskf by reading from the stream
    stateestimator.step_eskf();
    stateestimator.step_predictor();

    // Receiver: keep only the newest frame.
    bool new_cmd = false;
    while (radio.read(cmd_raw)) {
      new_cmd = true;
    }
    if (new_cmd) {
      // IMPORTANT: forgetting this will cause drone to fly away
      rpy_cmd = to_rpy_cmd(cmd_raw);
      loiter_cmd = to_loiter_cmd(cmd_raw);
    }

    uint32_t now = micros();
    // Failsafe: no valid frame recently -> throttle cut (state machine
    // disarms).
    constexpr uint32_t RC_TIMEOUT_US = 300000;
    if (now - cmd_raw.timestamp > RC_TIMEOUT_US) {
      rpy_cmd.throttle = 0.0f;
    }

    // Control acts on the current state, never on the delayed eskf.nominal.
    const NominalState &state = stateestimator.latest_state;
    // newest raw gyro sample
    ImuData newest_imu_sample;
    stateestimator.newest_imu(newest_imu_sample);

    // state machine uses rpy cmd for thrust 0-1
    statemachine.update(rpy_cmd, cmd_raw.C6, state, eskf.h_terrain, new_cmd);

    FlightState flightstate = statemachine.get_flightstate();

    const bool motors_allowed = statemachine.is_motors_allowed();
    const bool manual_attitude = statemachine.is_manual_attitude();
    const bool manual_throttle = statemachine.is_manual_throttle();

    /// reset flight controller when disarmed
    /// restart the eskf too, so odometry starts at each arming
    if (flightstate == DISARMED) {
      motor_device.write(0.0f, 0.0f, 0.0f, 0.0f);
      eskf.setup(newest_imu_sample.accel);
      eskf.h_terrain = 0.0f;
      // modifies the delayed eskf state: latest_state must rebuild from it
      stateestimator.request_rewind();
      reset_flight_controllers();
      goto logging;
    }

    if (!motors_allowed) {
      motor_device.write(0.0f, 0.0f, 0.0f, 0.0f);
      reset_flight_controllers();
      goto logging;
    }

    // manual thrust and throttle mode
    if (manual_attitude && manual_throttle) {
      pilot_controller.reset();
      EulerAngle angle_target{rpy_cmd.yaw_rate, rpy_cmd.pitch, rpy_cmd.roll};
      MotorAdjust m_adjust = atti_controller.compute_rpy_adjust(
          state.q, angle_target, newest_imu_sample.gyro);
      motor_device.write(rpy_cmd.throttle, m_adjust.yaw, m_adjust.pitch,
                         m_adjust.roll);
      goto logging;
    }

    // geometric control mode
    else {
      atti_controller.reset();
      // trajectory generator converts pilot command into set point
      // handles velocity versus position lock
      SetPoint sp;
      // geometric controller
      auto fM = pilot_controller.compute_forces_torques(loiter_cmd, state,
                                                        newest_imu_sample.gyro);

      // output to motors
      if (motors_allowed) {
        motor_device.write(fM);
      } else {
        motor_device.write(0.0f, 0.0f, 0.0f, 0.0f);
        reset_flight_controllers();
      }
      goto logging;
    }

  /// logging
  logging:
    if (pi.handle_timesync_req()) {
      pi.transmit();
    }
    if (pi.msg_due(RPiMessageType::ESKF_STATE)) {
      ESKFStatePayload payload =
          pack(stateestimator.latest_state, stateestimator.get_pred_last_ts(),
               eskf.h_terrain);
      pi.write(payload, RPiMessageType::ESKF_STATE);
    }
    vio_imu.update(imu_stream);
    pi.write(vio_imu.stream(), RPiMessageType::RAW_IMU);

    pi.transmit();
  }
}
