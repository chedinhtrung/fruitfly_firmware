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
#include "stateestimator.hpp"
#include "shared_types.hpp"
#include "statemachine.hpp"

// Set once the driver is constructed; ISRs ignore events until then.
ICM42688 *imu_driver_p = nullptr;
extern ImuSpiHw imu_hw; // defined in board.cpp

MTF02 *flow_driver_p = nullptr;
extern OpticalFlowHw flow_hw;

PPMReceiver *radio_p = nullptr;

extern ReceiverHw radio_hw;

// Flight logic ported from FlightControllerNanoV2
static ESKF eskf;
constexpr uint32_t ESKF_DELAY = 120000; // 120 millisec
static StateMachine statemachine;

static Stream<ImuData, 256> imu_stream;
static Stream<MTF02Data, 16> optical_flow_stream;

/// one writer, multiple reader stream of sensor data
/// for the delayed KF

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
  while (!imu.read(imu_data)) {
  };
  eskf.setup(imu_data.accel);

  StateEstimator stateestimator(eskf);

  PPMCommand cmd_raw{};
  PPMCommand rpy_cmd{};        // angle-mode mapping (throttle 0..1)
  PPMCommand pilot_vxyz_cmd{}; // velocity-mode mapping

  // Safety lock: start the loop only after a valid frame with throttle low.
  bool setup_lock = true;
  do {
    bool valid_frame = false;
    while (radio.read(cmd_raw)) {
      valid_frame = true;
    }
    if (valid_frame) {
      rpy_cmd = to_anglemode(cmd_raw);
      pilot_vxyz_cmd = to_vxyz_mode(cmd_raw);
      setup_lock = cmd_raw.C3 > 1050.0f;
    }
  } while (setup_lock);

  // Drop the IMU samples that piled up while waiting.
  imu.refresh();

  while (1) {
    stateestimator.feed_imustream(imu);
    stateestimator.feed_flowstream(flow);
    stateestimator.step_eskf();
    // forward propagate latest_state to the end of the imu stream
    stateestimator.step_predictor();
  }
}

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