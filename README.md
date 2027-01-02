# Custom Flight Computer

A flight computer I'm building from scratch as a student, with the end goal of flying my own DIY drone on it. Everything on the flight side is my own work: the PCB, the sensor drivers, the attitude and altitude estimation, and the flight software. The only things I'm buying are the ESC and the frame (plus the obvious stuff like motors, props and the battery).

## Hardware

- STM32F446 (same chip as the NUCLEO-F446RE I'm prototyping on)
- LSM6DSO32 IMU (accel + gyro) over SPI
- BMP388 barometer over I2C
- W25Q128 16 MB flash for the blackbox log, sharing the SPI bus with the IMU
- Custom 4-layer PCB designed in Altium, 30.5 x 30.5 mm mounting so it stacks with a standard 4in1 ESC

## Software

- FreeRTOS, with separate tasks for the IMU, barometer, logging and printing
- My own drivers for every sensor, written from the datasheets
- Mahony filter for roll and pitch
- Barometer + accelerometer fusion for height and climb speed
- Blackbox logging to flash at 50 Hz, dumped as CSV over serial

## Repo layout

- `Firmware/` - the STM32 project (CMake, STM32CubeMX)
- `Altium/` - schematics, PCB and my component libraries
- `docs/` - build log and photos

## Progress

The full build log, with what's done, what's next and the maths behind each stage, is in [docs/ROADMAP.md](docs/ROADMAP.md).

Right now Phase 1 (the full sensor stack running on a breadboard) is done, and I'm designing the PCB.
