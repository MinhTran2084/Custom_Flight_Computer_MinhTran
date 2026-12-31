# Flight Computer (and hopefully DIY drone later on) – Build Log & Roadmap

Custom STM32F446 flight computer: FreeRTOS, LSM6DSO32 IMU (SPI), BMP388 baro (I2C), W25Q128 flash (SPI). Started on a breadboard to prove everything works, then moving it onto a custom PCB.

---

## Phase 1 – Flight computer software (breadboard)

The image below shows the breadboard setup with the sensors wired in.
![Full sensor breadboard](media/phase1/Sensors-on-breadboard-wired.jpg)

### Stage 1 – FreeRTOS + LSM6DSO32 SPI driver – DONE
Accel + gyro at 100 Hz.

**Debug story – SPI only worked with the logic analyser plugged in:**
Before switching to jumper wires only, PiicoDev cables were used to communicate with sensors via SPI. Therefore only the black wire (GND) of the PiicoDev goes into the Nucleo board's GND, every other sensor was using the same GND via the IMU GND port, which is apparently bad, but I was not aware then. Without the logic analyser plugged in, the IMU either wasn't found (WHO_AM_I = 0x00) or returned garbage (every byte 0xEF). With the logic analyser plugged in for troubleshooting, the IMU suddenly reads correctly. Later I found out the analyser's ground clip acting as a second ground path. Root cause was ground bounce on one shared GND wire. Fixed by giving every board its own direct ground and lowering the GPIO slew rate.

Failure: sensor not found / garbage data:
![Failure: sensor not found / garbage data](media/phase1/UART-read-fail-or-garbage.jpg)

Clean read with analyser plugged in
![Clean read with analyser plugged in](media/phase1/UART-read-successfully.jpg)

### Stage 2 – Data-ready interrupt – DONE
INT1 → EXTI → semaphore.

At first the task just read the IMU on a timer. The problem is the IMU has its own little internal clock, and it doesn't match the STM32's. Mine is set to 104 Hz but actually runs at about 101 Hz, so a fixed timer would sometimes read the same sample twice or miss one. So now the IMU pulses its INT1 pin every time a new sample is ready. That pin triggers an interrupt on the STM32, the interrupt releases a semaphore, the task wakes up, reads once, then goes back to sleep. The sensor sets the pace now, and the CPU does nothing while waiting. Measured rate: 101 Hz.

### Stage 3 – Roll / pitch – DONE
Gyro + accel complementary filter.

**Turning raw numbers into actual angles:**
Sitting still on the desk, the gyro read about -0.57, -0.32 and +0.14 °/s instead of 0. That's the gyro's bias, and since the angle is calculated by adding up the gyro over time, that small error would add up to about 34° of fake tilt per minute. Fix: keep the board still for 2 seconds at boot, average 200 samples, then subtract that from every reading after (basically pressing "tare" on a kitchen scale).

```math
b = \frac{1}{200}\sum_{k=1}^{200} \omega_{raw,k}, \qquad \omega = \omega_{raw} - b
```

Gyro before tare
![Gyro before tare](media/phase1/gyro-before-tare.jpg)

Gyro after tare
![Gyro after tare](media/phase1/gyro-after-tare.jpg)

Then the angle itself. The accelerometer knows which way gravity points, so it can tell the tilt, but it jumps around when the board is shaken. The gyro is smooth but slowly drifts. So I combine them: every sample, 98% comes from the gyro and 2% from the accel. The gyro handles quick moves, the accel slowly pulls it back so it can't drift away. To check it, I left the board on the desk for about 15 minutes. The gyro-only angle drifted to 8° roll and 4.2° pitch, while the combined one stayed at 0.6°, right where the board was.

Angles from the accel (roll φ, pitch θ):

```math
\phi_{acc} = \operatorname{atan2}(a_y,\ a_z), \qquad \theta_{acc} = \operatorname{atan2}\left(-a_x,\ \sqrt{a_y^2 + a_z^2}\right)
```

Complementary filter, every sample (Δt measured with the cycle counter, about 9.9 ms):

```math
\phi \leftarrow \alpha\,(\phi + \omega_x \Delta t) + (1-\alpha)\,\phi_{acc}, \qquad \theta \leftarrow \alpha\,(\theta + \omega_y \Delta t) + (1-\alpha)\,\theta_{acc}, \qquad \alpha = 0.98
```

![Gyro-only drifting vs fused staying put](media/phase1/gyro-drift-vs-fused.jpg)

Two things I found while tilting it around:
- Tilting it close to 90° (standing it on its edge) makes the other angle go crazy. That's a known limit of storing orientation as roll/pitch angles (gimbal lock). A drone never leans that far, and it gets fixed later when I switch to quaternions (Mahony filter).
- The sample rate sometimes jumped to 150–200 Hz, this issue was identified to be due to a loose GND connection, after tightening it, it works flawlessly again. This solidifies the importance of having a GND plane on the PCB since every connection depends on it.

### Stage 4 – BMP388 altitude – DONE
Pressure + temperature over I2C, altitude worked out from pressure.

The barometer measures pressure, and the height is calculated from that. I got it measuring and computing height successfully, but the pressure varies so much that the height wanders by 1–2 m even with the board sitting still. I tried the sensor's built-in IIR filter, which smooths the quick jitter, but it didn't help much with the slow wandering, it's still ±1–2 m. The plan is to first upgrade the IMU fusion (Stage 5), then fuse the barometer with the accelerometer, which should smooth out the noise and lag a lot, plus re-zero the height on the ground right before take-off so the slow drift doesn't build up during a flight.

Height from pressure (standard atmosphere formula), where p₀ is the pressure averaged at boot:

```math
h = 44330 \left(1 - \left(\frac{p}{p_0}\right)^{0.1903}\right)
```

### Stage 5 – Mahony filter (quaternions) – DONE
Replaces the 98/2 complementary filter.

**From 98/2 to Mahony:**
The complementary filter from Stage 3 works like this: every tick, 98% of the angle comes from the gyro and 2% from the accel. Another way to see it: whatever error has built up gets shaved down by 2% every tick, so drift can never pile up. It worked well on the desk, but it had flaws:
- Roll and pitch are stored as two separate angles, so standing the board on its edge (90°) breaks the other angle.
- It treats roll and pitch as if they don't affect each other, which is only true for small tilts.
- The gyro bias is only measured once at boot. But the bias shifts a little as the chip warms up, and one day the gyro-only angle drifted 10° in about 8 minutes because of it.

So I switched to a Mahony filter. Instead of two angles, it stores the orientation as a quaternion. It describes any orientation and never breaks at any angle. Every sample it:
1. works out which way it expects gravity to point, based on its current orientation
2. compares that with which way the accel says gravity points
3. the difference between the two directions tells it how wrong it is, and around which axis
4. the P part pulls the estimate back toward the accel (the same job as the old 2%)
5. the I part adds up any error that keeps showing up in the same direction, which is the gyro bias, and cancels it, basically a tare that keeps updating while it runs
6. it ignores the accel whenever the total force isn't close to 1 g (shaking, bumps)

In equations, with q = (q₀, q₁, q₂, q₃) the orientation, a the accel reading, ω the tared gyro rate (rad/s), K_P = 1.0 and K_I = 0.3. The I part e_I starts at 0, and q starts from the accel's tilt at boot.

Measured gravity direction (normalised accel):

```math
\hat{a} = \frac{a}{\lVert a \rVert}
```

Expected gravity direction, from the current orientation:

```math
v = \begin{bmatrix} 2(q_1 q_3 - q_0 q_2) \\ 2(q_0 q_1 + q_2 q_3) \\ q_0^2 - q_1^2 - q_2^2 + q_3^2 \end{bmatrix}
```

Error (how wrong, and around which axis):

```math
e = \hat{a} \times v
```

I part (learns the bias) and corrected rate:

```math
e_I \leftarrow e_I + K_I\, e\, \Delta t, \qquad \omega' = \omega + K_P\, e + e_I
```

Rotate the orientation by the corrected rate, then normalise:

```math
q \leftarrow q + \tfrac{1}{2}\, q \otimes \begin{bmatrix} 0 \\ \omega' \end{bmatrix} \Delta t, \qquad q \leftarrow \frac{q}{\lVert q \rVert}
```

Back to roll and pitch for output:

```math
\phi = \operatorname{atan2}\big(2(q_0q_1 + q_2q_3),\ 1 - 2(q_1^2 + q_2^2)\big), \qquad \theta = \arcsin\big(2(q_0q_2 - q_3q_1)\big)
```

On the desk it gives the same steady 0.5° / 0.9° as before, the learned bias settles at a few mdps, and the gyro-only angle still wanders off next to it.

![Mahony staying steady while gyro-only drifts](media/phase1/mahony-vs-gyro.jpg)

### Stage 6 – Baro + accel fusion – NOT DONE
### Stage 7 – W25Q128 flash logging – NOT DONE

---

## Phase 2 – RC link (2× ESP32-C3, ESP-NOW → CRSF over UART)
Because of having a tight budget as a student, I decided to use two ESP32-C3 SuperMini since I already have them. Those two will communicate with each other, replacing the RC transmitter and receiver since it costs a fortune (for me).

### Stage 1 – Ground transmitter (joysticks + arm switch) – NOT DONE
### Stage 2 – Drone receiver → CRSF → STM32 – NOT DONE
### Stage 3 – CRSF decoder + failsafe – NOT DONE
### Stage 4 – Telemetry back to the laptop – NOT DONE

---

## Phase 3 – PCB v1 (4-layer, drone-ready)

### Stage 1 – Schematic – NOT DONE
### Stage 2 – Layout – NOT DONE
### Stage 3 – Order – NOT DONE
### Stage 4 – Bring-up – NOT DONE

---

## Phase 4 – Motor control (1 ESC + 1 motor, props off)

### Stage 1 – PWM / DShot output + arming – NOT DONE
### Stage 2 – Powered from a LiPo through the buck converter – NOT DONE
### Stage 3 – Battery voltage sensing – NOT DONE

---

## Phase 5 – Flight software

### Stage 1 – PID loops + motor mixer – NOT DONE
### Stage 2 – Safety: arm switch, failsafe, crash cut-off – NOT DONE
### Stage 3 – Hand-tilt tests (props off) – NOT DONE

---

## Phase 6 – The drone

### Stage 1 – Frame, 4-in-1 ESC, 4 motors – NOT DONE
### Stage 2 – Props off → tethered → first hover – NOT DONE
### Stage 3 – PID tuning – NOT DONE