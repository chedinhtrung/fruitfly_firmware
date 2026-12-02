#include "main.h"
#include "icm42688.hpp"

extern ICM42688 *imu_driver_p;

/// imu hardware wiring
extern SPI_HandleTypeDef hspi1;
extern TIM_HandleTypeDef htim2;
const ImuSpiHw imu_hw{&hspi1, IMU_CS_GPIO_Port, IMU_CS_Pin, &htim2,
                        TIM_CHANNEL_3};

/// route the interrupts to the correct devices
/// IMU uses PB10 for interrupt capture
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
  // IMU owns TIM2 Ch3 on PB10. Triggers IMU read when pulse captured
  if (imu_driver_p && htim->Instance == TIM2 &&
      htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) {
    imu_driver_p->handle_drdy(TIM2->CCR3);
  }
}

/// called when IMU SPI DMA transfer complete
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
  if (imu_driver_p && hspi->Instance == SPI1) { // from imu
    imu_driver_p->handle_spi_done();
  }
}

/// called when IMU SPI DMA transfer has an error
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
  if (imu_driver_p && hspi->Instance == SPI1) { // from imu
    imu_driver_p->handle_spi_error();
  }
}

/// called when MTF02 flow UART has new byte