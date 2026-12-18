The two UART devices on the FC are the radio and the optical flow. Both sends UART message following a protocol that has to be parsed byte by byte and check for checksums. In the case of the optical flow, it is the Micolink documented at https://micoair.com/optical_range_sensor_mtf-02p and for the radio it is an ibus frame https://github.com/mokhwasomssi/stm32_hal_ibus

The two UARTs just keep sending bytes and we have to read them, so they are setup in DMA circular mode. The DMA circular transfer has to be started by the constructor of the driver with `HAL_UARTEx_ReceiveToIdle_DMA` and hand it a buffer. In this mode, the DMA controller continuously copies new bytes into the buffer we gave it and incrementing a counter that represents a position in the buffer, with automatic wrap around. 

The STM32 fire interrupts when... 

- The line goes idle (the transmitter stopped sending)
- The buffer is half full 
- The buffer is full

Which is called by `HAL_UARTEx_RxEventCallback`

And hands us the index of where it is in the buf. We then parse the bytes up to that index (minding the wraparounds too ofc). 