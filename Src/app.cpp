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
#include "mathutils.hpp"
#include "motors.hpp"
#include "mtf02.hpp"
#include "receiver.hpp"
#include "shared_types.hpp"
#include "stm32f4xx_hal_spi.h"
#include "stm32f4xx_hal_tim.h"

// Set once the driver is constructed; ISRs ignore events until then.
ICM42688 *imu_driver_p = nullptr;
extern ImuSpiHw imu_hw; // defined in board.cpp

MTF02 *flow_driver_p = nullptr;
extern OpticalFlowHw flow_hw; // defined in board.cpp

PPMReceiver *radio_p;
extern ReceiverHw radio_hw;

void app(void) {
  // Constructed here (not at file scope) so they run after HAL_Init,
  // clock config and MX_*_Init. Static so they outlive app's stack frame.

  static ICM42688 imu_driver(imu_hw);
  imu_driver_p = &imu_driver;
  static ImuDevice imu(imu_driver); // calibrate() needs the ISRs running

  static MTF02 flow_driver(flow_hw);
  flow_driver.setup();
  flow_driver_p = &flow_driver;

  static ESKF eskf;
  imu.refresh();
  while (!imu.read())
    ;
  eskf.setup(imu.latest.accel);

  // receiver
  PPMReceiver radio(radio_hw);
  radio.setup();
  radio_p = &radio;

  // motors beeps after everything looks ok
  static Motors motors;
  motors.set_motor({0, 0, 0, 0});

  while (1) {
    if (imu.read()) {
      eskf.propagate(imu.latest);
    }
    radio.read();
    EulerAngle e = quaternionToEuler(eskf.nominal.q) * DEG_PER_RAD;
    logging::log(radio.latest);
  }
}
