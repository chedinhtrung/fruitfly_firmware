## Interrupt driven IMU reads 

- The IMU is configured to output a pulse on its DRDY (data ready) pin. 
- DRDY is fed into TIM2 CH3 in input capture direct mode. In this mode, CCR3 will save the value of CNT when TIM2 sees a rising edge. TIM2 has been configured to count at 1MHz, so the timestamp is with microsecond resolution. 
- An interrupt is raised, handled by the callback `HAL_TIM_IC_CaptureCallback`. It checks the source is TIM2 and CH3, then delegates the handling to the IMU driver code, passing the captured timestamp

- IMU driver has a method `handle_drdy`. It: 
    - Requests a slot (a pointer to an array element) in the IMU's ring buffer
    - The slot request can fail if the buffer is too full. Then it just drops the IMU sample and increment the drop counter
    - If the slot request succeeds, the slot (which is of type `RawImuData`) gets stamped with the timestamp. Then a SPI DMA transfer is setup to fill in the six int16 values. 
    - But also note we have a junk byte in `RawImuData` before that, because SPI is a byte swapper, and that junk byte is just crap that gets filled in when we send the 1 byte read register command to the IMU. 
    - Also note the 3 padding bytes before the junk byte. They are there to explicitly control where the padding is. We don't want the padding to come after the junk - that is where data goes. So padding has to come before the junk. 
    - This hassle is there because we want to do DMA SPI, and DMA is very dumb copy machine. 

- IMU driver has a method `handle_spi_done`. It is called by `HAL_SPI_TxRxCpltCallback` that fires when the SPI DMA transfer is complete. It "commits" the slot in the ring buffer, meaning it advances the head of the ring buffer one step forward.