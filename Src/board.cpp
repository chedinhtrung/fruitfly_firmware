#include "main.h"
#include "icm42688.hpp"
#include "abstract_drivers.hpp"
#include "mtf02.hpp"
#include "receiver.hpp"
#include "stm32f4xx_hal_uart.h"
#include "rpi.hpp"

extern ICM42688* imu_driver_p;
/// imu hardware wiring
extern SPI_HandleTypeDef hspi1;
extern TIM_HandleTypeDef htim2;
ImuSpiHw imu_hw{&hspi1, IMU_CS_GPIO_Port, IMU_CS_Pin, &htim2,
                        TIM_CHANNEL_3};

extern MTF02* flow_driver_p;
extern UART_HandleTypeDef huart1;
OpticalFlowHw flow_hw{&huart1};

extern PPMReceiver* radio_p;
extern UART_HandleTypeDef huart2;
ReceiverHw radio_hw{&huart2};

extern RPi* pi_p;
extern UART_HandleTypeDef huart5;
RPiHw pi_hw{&huart5};

/// route the interrupts to the correct devices

/// IMU uses PB10 for interrupt capture
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
  // IMU owns TIM2 Ch3 on PB10. Triggers IMU read when pulse captured
  if (imu_driver_p && htim == &htim2 &&
      htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) {
    imu_driver_p->handle_drdy(TIM2->CCR3);
  }
}

/// called when IMU SPI DMA transfer complete
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
  if (imu_driver_p && hspi == &hspi1) { // from imu
    imu_driver_p->handle_spi_done();
  }
}

/// called when IMU SPI DMA transfer has an error
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
  if (imu_driver_p && hspi == &hspi1) { // from imu
    imu_driver_p->handle_spi_error();
  }
}


extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
  /// called when MTF02 flow UART goes idle / buffer (half) full
  if (flow_driver_p && huart == &huart1) {
    flow_driver_p->handle_uart_dma_int(Size);
  }

  /// called when PPM receiver UART goes idle / buffer (half) full
  if (radio_p && huart == &huart2) {
    radio_p->handle_uart_dma_int(Size);
  }

  /// called when RPi received goes idle / buffer (half) full
  if (pi_p && huart == &huart5){
    pi_p->handle_uart_rx(Size);
  }
  
}

volatile uint32_t radio_uart_errors = 0; // DEBUG

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (flow_driver_p && huart == &huart1) {
    flow_driver_p->setup();  // reception was stopped: restart it
  }    

  if (radio_p && huart == &huart2) {
    radio_uart_errors++;  // DEBUG: disarm investigation
    radio_p->setup();  // reception was stopped: restart it
  }

  if (pi_p && huart == &huart5) {
    pi_p->handle_tx_error(); // no-op unless TX was stopped
    pi_p->handle_rx_error();
  }
}

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){
  if (pi_p && huart == &huart5){
    pi_p->handle_transmit_cplt();
  }
}