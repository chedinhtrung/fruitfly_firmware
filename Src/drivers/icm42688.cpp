#include "icm42688.hpp"
#include "abstract_drivers.hpp"
#include "main.h"
#include "shared_types.hpp"
#include "stm32f4xx_hal_gpio.h"
#include "stm32f4xx_hal_spi.h"
#include <cstdint>
#include <cstring>

ICM42688::ICM42688(ImuSpiHw hw) {
  hw_ = hw;
  select_bank(0);
  // WHO AM I
  uint8_t who_am_i;
  read_register(WHO_AM_I, &who_am_i, 1);
  if (who_am_i != 0x47) {
    ready = 0;
    return;
  }

  if (!config()) {
    ready = 0;
    return;
  };

  uint8_t v;
  read_register(PWR_MGMT0, &v, 1);
  if ((v & 0x0F) != 0x0F) {
    ready = 0;
    return;
  }

  select_bank(0);
  // start Tim2 ch3 used as IMU interrupt
  HAL_TIM_IC_Start_IT(hw.tim, TIM_CHANNEL_3);
  ready = true;
}

bool ICM42688::config() {
  // basic configs
  // turn on gyro and accel

  bool ok = true;
  ok &= modify_register(PWR_MGMT0, 0x3F, 0b00001111);
  HAL_Delay(1); // datasheet requires 200us of no reading and writing

  // gyro config: +-1000 dps, 1 kHz
  // WARNING: change the scale in message_helpers (firmware AND Pi) together with this
  ok &= modify_register(GYRO_CFG0, 0xEF, 0b00100110);
  lsb_per_dps = 32.8f;

  // accel config: +-16 g, 1 kHz
  ok &= modify_register(ACCEL_CFG0, 0xEF, 0b00000110);
  lsb_per_g = 2048.0f;

  // gyro DLPF order config
  ok &= modify_register(GYRO_CFG1, 0b11101100, 0b10000100);

  // accel DLPF order config
  ok &= modify_register(ACCEL_CFG1, 0b00011000, 0b00001000);

  // accel & gyro UI filter bandwidth, same as NanoV2:
  // [7:4] accel = 6 -> ODR/20 (~50 Hz), [3:0] gyro = 5 -> ODR/16 (~62 Hz)
  ok &= modify_register(GYRO_ACCEL_CFG0, 0xFF, 0x65);

  // imu side interrupt config

  // INT_CONFIG: use int2 pulsed, pushpull, active hi
  ok &= modify_register(INT_CFG, 0x38, 0b00011000);

  // INT_ASYNC_RESET must be cleared for INT1 to work
  ok &= modify_register(INT_CFG1, 0x10, 0x00);

  // route data ready to int 2
  ok &= modify_register(INT_SRC3, 0x08, 0x08);

  // DEBUG: readback of INT2 config
  {
    uint8_t v;
    read_register(INT_CFG, &v, 1);
    if ((v & 0x38) != 0x18)
      return false; // INT2 pulsed, push-pull, active high

    read_register(INT_CFG1, &v, 1);
    if (v & 0x10)
      return false; // INT_ASYNC_RESET cleared

    read_register(INT_SRC3, &v, 1);
    if (!(v & 0x08))
      return false; // data ready routed to INT2

    HAL_Delay(2);               // let a sample land
    read_register(0x2D, &v, 1); // INT_STATUS
    if (!(v & 0x08))
      return false; // DATA_RDY_INT set
  }

  // since the f405 is little endian, config the icm to be little endian
  // this doesn't matter if we use CPU to read bytes and parse, but
  // DMA is just a dumb copier
  modify_register(INTF_CFG0, 0x10, 0x00);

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

void ICM42688::empty_buf(){
  buf.empty();
}

/// called by HAL_TIM_IC_CaptureCallback
bool ICM42688::handle_drdy(uint32_t timestamp) {

  // if the previous transfer did not finish, drop the sample
  // otherwise the timestamp will overwrite the past one
  if (hw_.spi->State != HAL_SPI_STATE_READY) {
    buf.drop++;
    return false;
  }

  RawImuData *slot = buf.getSlot();
  if (slot == nullptr) {
    return false;
  }

  // timestamp from TIM2
  slot->timestamp = timestamp;

  // setup DMA transfer
  uint8_t start = IMU_DATA_START | 0x80;
  memset(&slot->junk, 0, 2 * sizeof(Vec3i16) + 1);
  slot->junk = start;
  HAL_GPIO_WritePin(hw_.cs_port, hw_.cs_pin, GPIO_PIN_RESET);

  auto ok = HAL_SPI_TransmitReceive_DMA(hw_.spi, &slot->junk, &slot->junk,
                                        2 * sizeof(Vec3i16) + 1);

  /// if DMA fails, cleanup
  if (ok != HAL_OK) {
    HAL_GPIO_WritePin(hw_.cs_port, hw_.cs_pin, GPIO_PIN_SET);
    buf.cancelSlot();
  }
  return ok == HAL_OK;
}

/// called by HAL_SPI_TxRxCpltCallback
void ICM42688::handle_spi_done() {
  HAL_GPIO_WritePin(hw_.cs_port, hw_.cs_pin, GPIO_PIN_SET);
  buf.commitSlot(); // advance buffer head
}

/// called by HAL_SPI_ErrorCallback
void ICM42688::handle_spi_error() {
  HAL_GPIO_WritePin(hw_.cs_port, hw_.cs_pin, GPIO_PIN_SET);
  buf.cancelSlot();
}