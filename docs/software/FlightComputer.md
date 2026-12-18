# Flight Computer 

The flight computer is either a RPi or a Radxa, communicating with the flight controller via UART at preferrably high enough baud rate.

For the Radxa (Radxa A7Z) it is either 115200 or 500kbauds. Standard values like 460800 dies because the Radxa clock can't divide it evenly!

### Writing to the Pi
The rpi core is just an UART byte pusher over DMA. It doesn't care what is being written. Converting and serializing messages is the responsibility of `build_msg_frame`.