#include "icm42688.hpp"
#include "abstract_imu_driver.hpp"
#include "main.h"
#include "stm32f4xx_hal_gpio.h"
#include "stm32f4xx_hal_spi.h"
#include <cstdint>
#include <cstring>

ICM42688::ICM42688(Icm42688Hw hw) {
  hw_ = hw;
  select_bank(0);
  // WHO AM I
  uint8_t who_am_i;
  read_register(WHO_AM_I, &who_am_i, 1);
  if (who_am_i != 0x47) {
    ready = 0;
    return;
  }

  if (!config()){ready = 0; return;};

  // start Tim2 ch3 used as IMU interrupt
  HAL_TIM_IC_Start_IT(hw.tim, TIM_CHANNEL_3);
  ready = true;
}

bool ICM42688::config(){
  // basic configs
  // turn on gyro and accel

  bool ok = false;
  ok |= modify_register(PWR_MGMT0, 0x3F, 0b00001111);
  HAL_Delay(1); // datasheet requires 200us of no reading and writing

  // gyro config
  ok |= modify_register(GYRO_CFG0, 0xEF, 0b01100110);
  lsb_per_dps = 131.0f;

  // accel config
  ok |= modify_register(ACCEL_CFG0, 0xEF, 0b01000110);
  lsb_per_g = 8192.0f;

  // gyro DLPF order config
  ok |= modify_register(GYRO_CFG1, 0b11101100, 0b10000100);

  // accel DLPF order config
  ok |= modify_register(ACCEL_CFG1, 0b00011000, 0b00001000);

  // accel & gyro bandwidth
  ok |= modify_register(GYRO_ACCEL_CFG0, 0xFF, 0x62);

  // imu side interrupt config

  // INT_CONFIG: use int2 pulsed, pushpull, active hi
  ok |= modify_register(INT_CFG, 0x38, 0b00011000);

  // INT_ASYNC_RESET must be cleared for INT1 to work
  ok |= modify_register(INT_CFG1, 0x10, 0x00);

  // route data ready to int 2
  ok |= modify_register(INT_SRC3, 0x08, 0x08);

  HAL_Delay(5);
  return ok;
}

bool ICM42688::read(RawImuData &out) { return buf.read(out); }

bool ICM42688::write_register(uint8_t reg, uint8_t *bytes, size_t len) {
  HAL_GPIO_WritePin(hw_.cs_port, hw_.cs_pin, GPIO_PIN_RESET);
  // start byte + register
  uint8_t start = reg & 0x7F;
  bool ok = HAL_SPI_Transmit(hw_.spi, &start, 1, 10) == HAL_OK;
  if (ok && len > 0) {
    ok = HAL_SPI_Transmit(hw_.spi, bytes, len, 10) == HAL_OK;
  }
  HAL_GPIO_WritePin(hw_.cs_port, hw_.cs_pin, GPIO_PIN_SET);

  return ok;
}

bool ICM42688::read_register(uint8_t reg, uint8_t *out, size_t len) {

  uint8_t start = reg | 0x80;
  memset(out, 0, len);
  HAL_GPIO_WritePin(hw_.cs_port, hw_.cs_pin, GPIO_PIN_RESET);
  bool ok = HAL_SPI_Transmit(hw_.spi, &start, 1, 10) == HAL_OK;
  if (ok && len > 0) {
    ok = HAL_SPI_TransmitReceive(hw_.spi, out, out, len, 10) == HAL_OK;
  }
  HAL_GPIO_WritePin(hw_.cs_port, hw_.cs_pin, GPIO_PIN_SET);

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