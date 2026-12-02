#ifndef ABSTR_DRIVER
#define ABSTR_DRIVER

#include "shared_types.hpp"
#include <cmath>
#include <cstddef>
#include <cstdint>
#include "main.h"
#include "stm32f4xx_hal_uart.h"

/// Abstract IMU driver class
/// An ImuDriver is responsible for talking over SPI with the IMU chip and
/// configuring only Timing, polling, calibration, remap etc. is done by the
/// ImuDevice class

/// hardware of the imu interface, dictated by CubeMX
struct ImuSpiHw {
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

class ReceiverDriver {
public:
    virtual ~ReceiverDriver() = default;
    virtual bool read(PPMCommand &cmd) = 0;
    virtual bool read(RPICommand &cmd) = 0;
    virtual bool write() { return false; }
};

class BarometerDriver {
public:
    virtual ~BarometerDriver() = default;
    virtual bool setup() = 0;
    virtual void kick() = 0;
    virtual bool read(BaroData &data) = 0;
    virtual bool write() { return false; }
};

struct OpticalFlowHw {
  UART_HandleTypeDef* huart;
};

class OpticalFlowDriver {
public:
    virtual ~OpticalFlowDriver() = default;
    virtual bool setup() = 0;
    virtual bool read(MTF02Data &data) = 0;
    virtual bool write() { return false; }
};

#endif