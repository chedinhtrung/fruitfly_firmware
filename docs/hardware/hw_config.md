## Hardware config for the Fruitfly FC 

### Motor PWM generation 
- Pins used: PC6 - PC9, assigned TIM8 CH1-CH4

Constraints: 
Since OneShot125 is used, the following constraints apply: 
- Can generate pulses in range 125us - 250us
- Duty cycle at max thrust (250us) less than 75% -> Empirically: $T_{PWM} \ge 350us$
- 125us (no thrust) must be exact. This means $125us / T_{PWM} \cdot (ARR+1)$ must be an integer 

- At least 10 bit resolution, or $125/1024$ microsecs per LSB.

According to $T_{PWM} = T_{TIM8} \cdot (ARR+1)(PSC+1)$, and TIM8 configured to take 168MHz clock source, PSC and ARR are chosen: 

- PSC = 7
- ARR = 7349

So that: 
- PWM period = 350us
- Zero throttle: CCR = 2625
- Max throttle: CCR = 5250

### Interrupt driven IMU reading 
- The ICM42688 is configured to output pulses on its INT2 pin and uses SPI
- TIM2 setup in capture mode, triggers an interrupt on rising edge and captures exact timestamp in its CCR register. The IRQ callback then calls the IMU driver's handle_drdy function that writes into its ring buffer.
- An IMU driver holds a ring buffer. Reading just means reading the tail of the ring buffer. But writing means 1. requesting the buffer to hand out a slot if available 2. hand it to DMA 3. when DMA finishes copying, it advances the head of the ring buffer (called "committing a slot"). 
- The ring buffer's head and tail has to be read and written in interrupt-safe way (with an atomic) to guard against compiler reordering that disrupts non-atomic read - modify - write.


