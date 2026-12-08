## Firmware for the Fruitfly FC
This is a firmware for the FruitflyFC https://github.com/chedinhtrung/FruitflyFC.

A previous flight-tested Arduino-based flight controller of mine was the FlightControllerNanoV2 (on github). 
This one will implement much of the same control algorithms, but more bare metal and not relying on Arduino, in order to make the timing constraints tight and enable direct HW control. It also benefit from interrupt driven IMU, which allows microsecond-accurate hardware timestamping. Also I just want to get really good at low level firmware.

### Dev environment
- STM32CubeMX for configuring hardware and toolchain
- VSCode editor
- CMake & ninja build system

### How to build 
```
cmake --preset Debug \ 
cmake --build build/debug
```
or use Release (needed since compute gets pretty tight)
### The docs 
- Hardware configs under /docs/hw_config.md
- State estimation theory under /docs/state_estimation