#include "icm42688.hpp"
#include "abstract_imu_driver.hpp"
#include "main.h"
#include "stm32f4xx_hal_gpio.h"
#include "stm32f4xx_hal_spi.h"
#include <cstdint>
#include <cstring>

ICM42688::ICM42688() {
  //hwsetup();

  select_bank(0);
  // WHO AM I
  uint8_t who_am_i;
  read_register(WHO_AM_I, &who_am_i, 1);
  if (who_am_i != 0x47) {
    ready = 0;
    return;
  }

  // basic configs
  // turn on gyro and accel
  uint8_t pwr_cfg = 0b00001111; // gyro LN mode, accel LN mode
  modify_register(PWR_MGMT0, 0x3F, pwr_cfg);

  // gyro config
  uint8_t gyro_cfg = 0b01100110; // 250dps range, 1kHz ODR
  modify_register(GYRO_CFG0, 0xEF, gyro_cfg);
  lsb_per_dps = 131.0f;

  // accel config
  uint8_t accel_cfg = 0b00100110; // 4g range
  modify_register(ACCEL_CFG0, 0xEF, accel_cfg);
  lsb_per_g = 8192.0f;

  // gyro DLPF order config
  uint8_t gyro_cfg1 = 0b10000100; // second order filter
  modify_register(GYRO_CFG1, 0b11101100, gyro_cfg1);

  // accel DLPF order config
  uint8_t accel_cfg1 = 0b00001000; // second order filter
  modify_register(GYRO_CFG1, 0b00011000, accel_cfg1);

  // accel & gyro bandwidth
  uint8_t bw_cfg = 0x62; // Accel = ODR/20 = 50Hz, gyro = ODR/5 = 200Hz
  modify_register(GYRO_ACCEL_CFG0, 0xFF, bw_cfg);

  // imu side interrupt config

  // INT2 pin config

  // Tim2 ch3 used as IMU interrupt 
  HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_3);

  ready = true;
}

bool ICM42688::read(RawImuData &out){
  return false;
}

bool ICM42688::write_register(uint8_t reg, uint8_t *bytes, size_t len) {
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
  // start byte + register
  uint8_t start = reg & 0x7F;
  bool ok = HAL_SPI_Transmit(&hspi1, &start, 1, 10) == HAL_OK;
  if (ok && len > 0) {
    ok = HAL_SPI_Transmit(&hspi1, bytes, len, 10) == HAL_OK;
  }
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

  return ok;
}

bool ICM42688::read_register(uint8_t reg, uint8_t *out, size_t len) {

  uint8_t start = reg | 0x80;
  memset(out, 0, len);
  bool ok = HAL_SPI_Transmit(&hspi1, &start, 1, 10) == HAL_OK;
  if (ok && len > 0) {
    ok = HAL_SPI_TransmitReceive(&hspi1, out, out, len, 10) == HAL_OK;
  }
  return ok;
}

bool ICM42688::select_bank(uint8_t bank) {
  if (bank > 4) {
    return false;
  };
  return write_register(REG_BANK_SEL, &bank, 1);
}

bool ICM42688::modify_register(uint8_t reg, uint8_t mask, uint8_t value) {
  uint8_t v;
  if (!read_register(reg, &v, 1))
    return false;
  v = (v & ~mask) | (value & mask);
  return write_register(reg, &v, 1);
}