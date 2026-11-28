#include "app.h"
#include "config.hpp"
#include "icm42688.hpp"
#include "imu.hpp"
#include "main.h"
#include "motors.hpp"
#include "shared_types.hpp"
#include "stm32f4xx_hal_spi.h"
#include "stm32f4xx_hal_tim.h"

extern SPI_HandleTypeDef hspi1;
extern TIM_HandleTypeDef htim2;

const Icm42688Hw imu_hw{
    &hspi1, 
    IMU_CS_GPIO_Port, 
    IMU_CS_Pin, 
    &htim2,
    TIM_CHANNEL_3
};

void app(void) {

  ICM42688 imu_driver(imu_hw);
  ImuDevice imu(imu_driver);
  Motors motors;

  while (1) {
  }
}