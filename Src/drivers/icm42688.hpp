#ifndef I428P
#define I428P

#include "abstract_imu_driver.hpp"
#include "shared_types.hpp"
#include <cstdint>
#include "ring_buf.hpp"

#define IMU_RINGBUF_SIZE 16 // readings

class ICM42688 : public ImuDriver {
public:
  ICM42688(Icm42688Hw hw);
  bool read(RawImuData &out) override;
  bool ready = 0;
  RingBuffer<RawImuData, IMU_RINGBUF_SIZE> buf;

  /// callback when INT fires
  /// sets up DMA to receive IMU data
  bool handle_drdy(uint32_t timestamp);

  /// callback for DMA-done interrupt
  void handle_spi_done();

  /// callback when SPI errors
  void handle_spi_error();

  /// empties the buffer 
  void empty_buf() override;

protected:
  // bool hwsetup() override;
  bool config();
  bool write_register(uint8_t reg, uint8_t *bytes, size_t len);
  bool read_register(uint8_t reg, uint8_t *out, size_t len);
  bool select_bank(uint8_t bank);
  bool modify_register(uint8_t reg, uint8_t mask, uint8_t value);

  Icm42688Hw hw_;

  // Register addresses from datasheet
  static constexpr uint8_t WHO_AM_I = 0x75;
  static constexpr uint8_t REG_BANK_SEL = 0x76;

  static constexpr uint8_t IMU_DATA_START = 0x1f;
  static constexpr uint8_t PWR_MGMT0 = 0x4e;
  static constexpr uint8_t GYRO_CFG0 = 0x4F;
  static constexpr uint8_t ACCEL_CFG0 = 0x50;
  static constexpr uint8_t GYRO_CFG1 = 0x51;
  static constexpr uint8_t GYRO_ACCEL_CFG0 = 0x52;
  static constexpr uint8_t ACCEL_CFG1 = 0x53;
  static constexpr uint8_t INT_CFG = 0x14;
  static constexpr uint8_t INT_CFG0 = 0x63;
  static constexpr uint8_t INT_CFG1 = 0x64;
  static constexpr uint8_t INT_SRC3 = 0x68;
  static constexpr uint8_t INTF_CFG0 = 0x4C;
};

#endif