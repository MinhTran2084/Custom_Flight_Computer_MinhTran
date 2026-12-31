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
\phi_{acc} = \mathrm{atan2}(a_y,\ a_z), \qquad \theta_{acc} = \mathrm{atan2}\left(-a_x,\ \sqrt{a_y^2 + a_z^2}\right)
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

Barometer drifts despite the sensor staying still for a while:
![Failure: sensor not found / garbage data](media/phase1/baro-drift.jpg)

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
\phi = \mathrm{atan2}\big(2(q_0q_1 + q_2q_3),\ 1 - 2(q_1^2 + q_2^2)\big), \qquad \theta = \arcsin\big(2(q_0q_2 - q_3q_1)\big)
```

On the desk it gives the same steady 0.5° / 0.9° as before, the learned bias settles at a few mdps, and the gyro-only angle still wanders off next to it.

![Mahony staying steady while gyro-only drifts](media/phase1/mahony-vs-gyro.jpg)

### Stage 6 – Baro + accel fusion – DONE
Accelerometer + barometer fused into height and climb speed.

**Why fuse them:**
The barometer on its own is noisy and lags behind (the IIR filter smooths it but delays it). The accelerometer reacts instantly to moving up or down, but to get height from it you have to add it up twice (acceleration → speed → height), so any tiny error grows really fast. So it's the same idea as Mahony, one level up: the accel predicts, the baro corrects.

The trick is that the accelerometer measures along the board's axes, not the world's. If the board is tilted 30° while hovering, gravity splits between Z and X, and if you naively used Z as "vertical" it would think it's falling at 1.3 m/s². So I use Mahony's "up" direction (the same v from Stage 5) to pull out only the part of the acceleration that points straight up, then subtract gravity.

Another small thing: at rest my accel reads about 1.02 g, not exactly 1.00 (a small scale error). Subtracting 1.00 would leave a fake 0.02 g push upwards that blows up when integrated twice, so during the boot tare it also measures what "1 g" really reads on this chip (g_ref). Whatever tiny offset is still left, the filter learns it over time (b), the same way Mahony's I part learns the gyro bias.

Then there's the drift problem from Stage 4: the air pressure itself changes. So there are two modes, switched with the blue button for now (later it'll be the arm switch on the transmitter):
- ground: "0 m" keeps slowly following the air, so the weather/room drift never builds up
- ARMED: "0 m" is frozen at that moment, and from then on it measures height above the take-off spot

Every new baro sample (25 Hz), on the ground the reference follows the air (β = 0.01, about 4 s), and the baro height is:

```math
p_0 \leftarrow p_0 + \beta\,(p - p_0) \quad \text{(ground only)}, \qquad h_b = 44330 \left(1 - \left(\frac{p}{p_0}\right)^{0.1903}\right)
```

Every IMU sample (100 Hz), with u the "up" direction from Mahony (Stage 5), a the accel reading in g, h the fused height, w the climb speed and b the learned accel offset:

Vertical acceleration (only the part along "up", minus what gravity reads at rest):

```math
a_{up} = \left(u \cdot a - g_{ref}\right) g = \left(u_x a_x + u_y a_y + u_z a_z - g_{ref}\right) g
```

Correct with the baro, whenever a new baro height arrives (Δt_b = 0.04 s):

```math
\varepsilon = h_b - h, \qquad h \leftarrow h + K_1\,\varepsilon\,\Delta t_b, \qquad w \leftarrow w + K_2\,\varepsilon\,\Delta t_b, \qquad b \leftarrow b - K_3\,\varepsilon\,\Delta t_b
```

Predict with the accel:

```math
w \leftarrow w + (a_{up} - b)\,\Delta t, \qquad h \leftarrow h + w\,\Delta t
```

The three gains come from one tuning knob, τ = 1.5 s (how long the accel is trusted before the baro pulls it back):

```math
K_1 = \frac{3}{\tau}, \qquad K_2 = \frac{3}{\tau^2}, \qquad K_3 = \frac{1}{\tau^3}
```

**Results:**
On the ground it stays within about ±5 cm for 15+ minutes, because the reference keeps following the air. The quick lift test works: arm it, lift the board about 1 m, and the fused height jumps straight away with a sensible climb speed, while the baro-only height lags half a second behind, then both come back to about 0 when I put it down.
Armed and sitting still indoors is harder: the fused height slowly wanders by up to about 0.5–1.5 m. The fused and baro heights agree almost exactly the whole time and roll/pitch don't move, so it's not the filter. The room's pressure was swinging by 15–20 Pa within a couple of minutes, most likely the AC cycling. Nothing on the drone can tell "the air changed" from "I moved", so outdoors with re-arming before each flight it should only drift tens of cm per flight. Indoor drones get around this with a downward laser rangefinder instead of the baro.

![Fused height vs baro height](media/phase1/baro-fusion.jpg)

### Stage 7 – W25Q128 flash logging (blackbox) – DONE
Records flight data into the 16 MB flash so it can be read back after a flight.

The flash sits on the same SPI bus as the IMU, so first I made the IMU SPI-only (turned off its I2C and I3C interfaces, the same thing INAV's driver does), otherwise flash traffic on the shared wires could be mistaken for I2C messages. Then a quick driver test: the JEDEC ID read back as EF4018 (Winbond, 128 Mbit), and erasing, writing and reading back a full page gave 0 bad bytes.

Since the IMU and the flash now share SPI1, they take turns using a mutex. The logger only holds the bus while actually sending bytes (well under a millisecond), and waits for the slow erase/program steps with the bus released, so the IMU still runs at 100 Hz while recording.

How it works: while ARMED, the IMU task hands a 32-byte record to a queue every 2nd sample (50 Hz): time, roll, pitch, fused height, climb speed, baro height, and the raw accel and gyro. A low-priority logger task packs them into 256-byte pages and writes them to the flash, erasing each 4 KB sector just before it enters it. That's about 1.6 KB/s, so the 16 MB fits roughly 2.9 hours. At boot it scans the flash to find where the last log ended and continues from there, so logs survive power-off.

Reading it back is done over the serial terminal: d dumps the whole log as CSV (paste straight into Excel), e erases it, and l turns the live printout on/off. Tested on the bench: records every 20 ms, 0 lost records, and the log is still there after unplugging the board.

Phase 1 is basically done. Last thing is an outdoor test on a power bank to get a proper plot of fused vs baro height.

![Blackbox CSV dump](media/phase1/blackbox-dump.jpg)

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
