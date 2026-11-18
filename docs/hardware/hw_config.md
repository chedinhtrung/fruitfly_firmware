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