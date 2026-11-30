#ifndef ABSTR_IMU_DRIVER
#define ABSTR_IMU_DRIVER

#include "shared_types.hpp"
#include <cmath>
#include <cstddef>
#include <cstdint>
#include "main.h"

/// Abstract IMU driver class
/// An ImuDriver is responsible for talking over SPI with the IMU chip and
/// configuring only Timing, polling, calibration, remap etc. is done by the
/// ImuDevice class

/// hardware of the imu interface, dictated by CubeMX
struct Icm42688Hw {
  SPI_HandleTypeDef *spi;
  GPIO_TypeDef      *cs_port;
  uint16_t           cs_pin;
  TIM_HandleTypeDef *tim;
  uint32_t           tim_channel;
};

class ImuDriver {
public:
  virtual ~ImuDriver() = default;
  //virtual bool hwsetup() = 0;
  virtual bool read(RawImuData &out) = 0;
  virtual void empty_buf(){}; 
  float lsb_per_dps = -1;
  float lsb_per_g = -1;
};

#endif