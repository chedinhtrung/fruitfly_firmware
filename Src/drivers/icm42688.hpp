#ifndef I428P
#define I428P

#include "abstract_imu_driver.hpp"
#include "main.h"
#include "shared_types.hpp"
#include "stm32f4xx_hal_spi.h"
#include "stm32f4xx_hal_tim.h"
#include <cstdint>
#include "ring_buf.hpp"

#define IMU_RINGBUF_SIZE 10 // readings

extern SPI_HandleTypeDef hspi1;
extern TIM_HandleTypeDef htim2;

class ICM42688 : public ImuDriver {
public:
  ICM42688();
  bool read(RawImuData &out) override;
  bool ready = 0;
  RingBuffer<RawImuData, IMU_RINGBUF_SIZE> bug;

protected:
  // bool hwsetup() override;
  bool write_register(uint8_t reg, uint8_t *bytes, size_t len);
  bool read_register(uint8_t reg, uint8_t *out, size_t len);
  bool select_bank(uint8_t bank);
  bool modify_register(uint8_t reg, uint8_t mask, uint8_t value);

  // Register addresses from datasheet
  static constexpr uint8_t WHO_AM_I = 0x75;
  static constexpr uint8_t REG_BANK_SEL = 0x76;

  static constexpr uint8_t IMU_DATA_START = 0x1f;
  static constexpr uint8_t PWR_MGMT0 = 0x4e;
  static constexpr uint8_t GYRO_CFG0 = 0x4F;
  static constexpr uint8_t ACCEL_CFG0 = 0x50;
  static const uint8_t GYRO_CFG1 = 0x51;
  static const uint8_t GYRO_ACCEL_CFG0 = 0x52;
  static const uint8_t ACCEL_CFG1 = 0x53;
  static const uint8_t INT_CFG = 0x14;
  static const uint8_t INT_CFG0 = 0x63;
  static const uint8_t INT_CFG1 = 0x64;
  static const uint8_t INT_SRC3 = 0x68;
};

#endif