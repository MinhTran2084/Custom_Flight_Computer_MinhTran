# Flight Computer (and hopefully DIY drone later on) – Build Log & Roadmap

Custom STM32F446 flight computer: FreeRTOS, LSM6DSO32 IMU (SPI), BMP388 baro (I2C), LIS3MDL mag (I2C), W25Q128 flash (SPI). Started on a breadboard to prove everything works, then moving it onto a custom PCB.

## Phase 1 – Flight computer software (breadboard)
- DONE – FreeRTOS + LSM6DSO32 SPI driver, accel + gyro at 100 Hz
- NOT DONE – Data-ready interrupt (INT1 → EXTI → semaphore)
- NOT DONE – Roll / pitch (gyro + accel complementary filter)
- NOT DONE – BMP388 altitude
- NOT DONE – LIS3MDL heading
- NOT DONE – W25Q128 flash logging

![Full sensor breadboard](media/phase1/Sensors-on-breadboard-wired.jpg)

**Debug story – SPI only worked with the logic analyser plugged in:**
Before switching to jumper wires only, PiicoDev cables were used to communicated with sensors via SPI.
Therefore only the black wire (GND) of the PiicoDev goes into the Nucleo board's GND, every other
sensor was using the same GND via the IMU GND port, which is apparently bad, but I was not aware then.
Without the logic analyser plugged in, the IMU either wasn't found (WHO_AM_I = 0x00) or returned garbage (every byte 0xEF).
With the logic analyser plugged in for troubleshooting, the IMU suddenly reads correctly.
Later I found out the analyser's ground clip acting as a second ground path.
Root cause was ground bounce on one shared GND wire. Fixed by giving every board its own
direct ground and lowering the GPIO slew rate.

![Failure: sensor not found / garbage data](media/phase1/UART-read-fail-or-garbage.jpg)
![Clean read with analyser plugged in](media/phase1/UART-read-successfully.jpg)

## Phase 2 – RC link (2× ESP32-C3, ESP-NOW → CRSF over UART)
Because of having a tight budget as a student, I decided to use two ESP32-C3 SuperMini since I already have them.
Those two will communicate with each other, replacing the RC transmitter and receiver since it costs a fortune (for me).
- NOT DONE – Ground transmitter (joysticks + arm switch)
- NOT DONE – Drone receiver → CRSF → STM32
- NOT DONE – CRSF decoder + failsafe
- NOT DONE – Telemetry back to the laptop

## Phase 3 – PCB v1 (4-layer, drone-ready)
- NOT DONE – Schematic
- NOT DONE – Layout
- NOT DONE – Order
- NOT DONE – Bring-up

## Phase 4 – Motor control (1 ESC + 1 motor, props off)
- NOT DONE – PWM / DShot output + arming
- NOT DONE – Powered from a LiPo through the buck converter
- NOT DONE – Battery voltage sensing

## Phase 5 – Flight software
- NOT DONE – PID loops + motor mixer
- NOT DONE – Safety: arm switch, failsafe, crash cut-off
- NOT DONE – Hand-tilt tests (props off)

## Phase 6 – The drone
- NOT DONE – Frame, 4-in-1 ESC, 4 motors
- NOT DONE – Props off → tethered → first hover
- NOT DONE – PID tuning