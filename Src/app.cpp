#include "app.h"
#include "config.hpp"
#include "fc_math.hpp"
#include "icm42688.hpp"
#include "imu.hpp"
#include "main.h"
#include "motors.hpp"
#include "shared_types.hpp"
#include "stm32f4xx_hal_spi.h"
#include "stm32f4xx_hal_tim.h"
#include "logging/usb_serial.hpp"
#include "mathutils.hpp"

extern SPI_HandleTypeDef hspi1;
extern TIM_HandleTypeDef htim2;

const ImuSpiHw imu_hw{&hspi1, IMU_CS_GPIO_Port, IMU_CS_Pin, &htim2,
                        TIM_CHANNEL_3};

// Set once the driver is constructed; ISRs ignore events until then.
static ICM42688 *imu_driver_p = nullptr;

void app(void) {
  // Constructed here (not at file scope) so they run after HAL_Init,
  // clock config and MX_*_Init. Static so they outlive app's stack frame.
  static Motors motors;
  motors.set_motor({0, 0, 0, 0});

  static ICM42688 imu_driver(imu_hw);
  imu_driver_p = &imu_driver;
  static ImuDevice imu(imu_driver); // calibrate() needs the ISRs running

  uint32_t previous = TIM2->CNT;

  EulerAngle a{0,0,0};
  eulerToQuaternion(a);

  while (1) {
    ImuData data;
    bool new_data = imu.read(data);
    usb_serial.update(); // keep queued log output draining
    if (TIM2->CNT - previous > 50000 && new_data){
      usb_serial.printf("az %.3f\r\n", data.accel.z);
      previous = TIM2->CNT;
    }
  }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
  // IMU owns TIM2 Ch3 on PB10. Triggers IMU read when pulse captured
  if (imu_driver_p && htim->Instance == TIM2 &&
      htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) {
    imu_driver_p->handle_drdy(TIM2->CCR3);
  }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
  if (imu_driver_p && hspi->Instance == SPI1) { // from imu
    imu_driver_p->handle_spi_done();
  }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
  if (imu_driver_p && hspi->Instance == SPI1) { // from imu
    imu_driver_p->handle_spi_error();
  }
}