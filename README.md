# ESP32 Differential Drive Base

ESP-IDF firmware for a **two-wheeled, stepper-driven robot base**. It runs on an Arduino Nano ESP32 (ESP32-S3) with two TMC2209 stepper drivers.

Another device, such as a single-board computer or a microcontroller, sends a body velocity over UART: forward speed *v* in m/s and turn rate *ω* in rad/s. The firmware converts it to wheel speeds, applies an acceleration limit, and generates STEP pulses in hardware. If commands stop arriving, it brings the robot to a controlled stop. It also checks the drivers continuously and reconfigures them if they reset or stop responding.

- **Hardware step generation.** MCPWM makes the STEP pulses, so there is no timing jitter from software.
- **Hardware step counting.** PCNT counts the STEP/DIR pins to give each wheel's position.
- **1 kHz acceleration ramp.** Both wheels are scaled together, so they reach their targets at the same time and the robot keeps its curve while it speeds up or slows down.
- **Speed limit that keeps the turn shape.** If a command would push one wheel past the limit, both wheels slow down by the same factor, so the turning radius stays the same.
- **TMC2209 setup over UART.** Current, microstepping, spreadCycle/stealthChop and direction are written to both drivers on one shared single-wire bus, and the important settings are read back to confirm them.
- **Safety behavior.** A command watchdog, driver supervision (lost driver, chip reset, overtemperature or short, low motor voltage), drivers that are only enabled while needed, and an RGB status LED.

---

## Hardware

| Part | Notes |
| --- | --- |
| Arduino Nano ESP32 | ESP32-S3; programmed with ESP-IDF instead of Arduino |
| 2 × TMC2209 driver modules | Default sense resistor 0.11 Ω (BIGTREETECH TMC2209 V1.3) |
| 2 × NEMA stepper motors | 200 full steps/rev by default |
| Wheels | 32.5 mm radius and 200 mm track width by default |
| Motor supply (VM) | As required by your motors and drivers |
| Host controller | Sends velocity commands over UART at 115200 baud |

### Wiring

GPIO numbers are the ESP32-S3 GPIOs used in the code. The Nano label column is the matching header pin on the Arduino Nano ESP32.

| GPIO | Nano label | Connects to | Purpose |
| --- | --- | --- | --- |
| 43 | D1 / TX | Both TMC2209 `PDN_UART`, through a 1 kΩ resistor | TMC UART TX |
| 44 | D0 / RX | Both TMC2209 `PDN_UART`, directly | TMC UART RX |
| 14 | A7 | Both TMC2209 `EN` | Driver enable (active low) |
| 10 | D7 | Left TMC2209 `STEP` | Left step |
| 9 | D6 | Left TMC2209 `DIR` | Left direction |
| 17 | D8 | Right TMC2209 `STEP` | Right step |
| 21 | D10 | Right TMC2209 `DIR` | Right direction |
| 11 | A4 | Host RX | Command UART TX (unused, but configured) |
| 12 | A5 | Host TX | Command UART RX |
| 46 / 0 / 45 | — | On-board RGB LED | Red / green / blue status |

**TMC2209 addresses.** Both drivers share one UART bus. Each driver's MS1/MS2 pins set its address (address = MS1 + 2 × MS2):

| Driver | Address | MS1 | MS2 |
| --- | --- | --- | --- |
| Left | 0 | GND | GND |
| Right | 1 | VIO | GND |

Because the MS pins are used for the address, microstepping is set over UART, not by the pins.

**Single-wire UART.** The TMC2209 receives and transmits on the same `PDN_UART` pin. Connect RX directly to it, and connect TX through a ~1 kΩ resistor. The driver code expects to read back an echo of every byte it sends, so this is required.

> Use a common ground between the ESP32, the drivers and the host. Don't connect or disconnect motors while VM is powered.

---

## Building and flashing

You need [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/get-started/). The defaults were saved with v6.1.

```bash
. $IDF_PATH/export.sh
```

```bash
idf.py set-target esp32s3
```

```bash
idf.py build
```

```bash
idf.py -p /dev/ttyACM0 flash monitor
```

[sdkconfig.defaults](sdkconfig.defaults) selects the ESP32-S3, puts the log console on USB CDC (so UART0's pins are free for the TMC bus), and sets the FreeRTOS tick to 1 kHz, which the 1 kHz ramp task needs.

> **Nano ESP32 tip:** if `idf.py flash` can't connect, put the board into the ESP32-S3 ROM bootloader. Connect the **B1** pad to **GND**, press **reset**, then remove the jumper after flashing.

---

## Configuration

All settings are `#define`s at the top of [main/TMC_Motion_Controller.c](main/TMC_Motion_Controller.c).

### Drivers

| Setting | Default | Meaning |
| --- | --- | --- |
| `TMC_RMS_CURRENT` | `1000` | Motor run current, mA RMS |
| `TMC_HOLD_PERCENT` | `50` | Standstill current as a percentage of run current |
| `TMC_MICROSTEP` | `16` | Microsteps per full step (1–256, power of two) |
| `TMC_SPREADCYCLE` | `1` | `1` = spreadCycle (more torque), `0` = stealthChop (quieter) |
| `TMC_CHECK_MS` | `500` | How often each driver is checked or retried |

The right motor's direction is inverted in the driver (`tmc_info[]`), because it is mounted as a mirror image of the left one. If your base drives backwards or spins in place when it should go straight, change the `invert` flags there.

If your driver modules use a different sense resistor, define `TMC2209_RSENSE` (in ohms) to match. Otherwise the current setting will be wrong.

### Robot geometry and limits

| Setting | Default | Meaning |
| --- | --- | --- |
| `WHEEL_RADIUS_M` | `0.0325` | Wheel radius, m |
| `TRACK_WIDTH_M` | `0.2` | Distance between the wheels' contact points, m |
| `FULL_STEPS_PER_REV` | `200` | Motor full steps per revolution |
| `MAX_STEPS_PER_SEC` | `50000` | Wheel speed limit, steps/s |
| `MAX_ACCEL` | `50000` | Wheel acceleration limit, steps/s² |

With the defaults, one metre of travel is 3200 / (2π × 0.0325) ≈ **15 670 steps**. That makes the speed limit ≈ **3.2 m/s** and the acceleration limit ≈ **3.2 m/s²**. Real motors will probably stall well before that speed, so set these from testing.

The step timer has a 16-bit period at 10 MHz, so the slowest step rate is about 154 steps/s (≈ 1 cm/s at the wheel with the defaults). A wheel commanded slower than that stops.

### Command link

| Setting | Default | Meaning |
| --- | --- | --- |
| `CMD_UART` | `UART_NUM_2` | UART used for commands |
| `CMD_TX_PIN` / `CMD_RX_PIN` | `11` / `12` | Command UART pins |
| `CMD_BAUD` | `115200` | Baud rate |
| `CMD_TIMEOUT_MS` | `250` | The robot stops if no valid frame arrives within this time |
| `CONTROL_HZ` | `100` | Main control loop rate |

---

## Command protocol

Each command is a 10-byte frame sent on the command UART (8N1, 115200 baud):

```
offset  size  field
0       1     0xAA                header
1       4     v   float32 LE      forward speed, m/s (+ forward)
5       4     ω   float32 LE      turn rate, rad/s (+ counter-clockwise / left)
9       1     CRC-8               poly 0x07, init 0x00, no reflection, no final XOR,
                                  over bytes 0..8 (CRC-8/SMBUS)
```

- Frames with a bad CRC, or with values that are NaN or infinite, are dropped. The receiver resynchronizes on the next `0xAA` byte.
- The firmware keeps the latest valid command. It does not reply.
- **Send commands continuously.** Anything faster than 4 Hz (one frame per 250 ms) works; 20–50 Hz is typical. If frames stop for `CMD_TIMEOUT_MS`, the robot ramps down to a stop and then disables the drivers.

Python example (with [pyserial](https://pypi.org/project/pyserial/)):

```python
import struct, time, serial

def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c

def frame(v: float, w: float) -> bytes:
    body = b"\xAA" + struct.pack("<ff", v, w)
    return body + bytes([crc8(body)])

with serial.Serial("/dev/ttyUSB0", 115200) as port:
    while True:                         # drive a gentle left arc
        port.write(frame(0.2, 0.5))
        time.sleep(0.05)                # 20 Hz, well inside the 250 ms timeout
```

---

## How it works

```
 Host ──UART──► uart_cmd task ──(v, ω)──► main loop @ 100 Hz
                                            │  watchdog + driver health
                                            ▼
                                     diff_drive_set(v, ω)
                                            │  v ± ω·track/2 → steps/s per wheel
                                            ▼
                                       ramp task @ 1 kHz (core 1)
                                            │  accel-limited, both wheels scaled together
                                            ▼
                         stepper_set_rate ──► MCPWM timer ──► STEP pin ──► TMC2209
                                                               │
                                                     PCNT ◄────┘ (position)

 tmc_watch task @ 2 Hz ──single-wire UART──► both TMC2209s (check, reconfigure)
```

| Module | Role |
| --- | --- |
| [main/TMC_Motion_Controller.c](main/TMC_Motion_Controller.c) | Settings, start-up, main control loop, driver supervision, LED |
| [main/uart_cmd.c](main/uart_cmd.c) | Receives and checks command frames, and stores the latest one |
| [main/diff_drive.c](main/diff_drive.c) | Converts body velocity to wheel speeds and back |
| [main/ramp.c](main/ramp.c) | 1 kHz acceleration limiter for both wheels |
| [main/stepper_motion.c](main/stepper_motion.c) | MCPWM step generation and PCNT step counting for one wheel |
| [main/tmc2209.c](main/tmc2209.c) | Minimal TMC2209 UART driver: register access, current, microsteps, mode, direction, enable |

**Step generation.** Each wheel has its own MCPWM timer, with a 10 MHz tick. The STEP pin goes high at mid-period, and the period only changes at a period boundary, so speed changes never produce a short or partial pulse. When the motor stops, it stops at the end of a period with STEP low. The pulse counter counts STEP rising edges and reads the DIR pin to decide whether to count up or down. This gives a signed 32-bit wheel position from the pulses that were actually sent.

**Driver supervision.** Every 500 ms each TMC2209's `GSTAT` register is read:

| Condition | Action |
| --- | --- |
| No reply | Mark the driver down and retry configuration |
| `reset` flag (for example, after a VM dip) | Reconfigure, because the driver's settings are back to defaults |
| `drv_err` (overtemperature or short) | Hold the drivers off for one check period to clear the latched fault, then reconfigure |
| `uv_cp` (charge-pump undervoltage) | Log a warning and clear the flag |

While either driver is down, the robot is commanded to stop.

**Enable logic.** EN is shared by both drivers and is active low. It is only pulled low when commands are fresh *and* both drivers are healthy. When either condition fails, the ramp brings both wheels to a stop first, and only then is EN released. This keeps the motors from losing holding torque while still moving.

### Status LED

| LED | Meaning |
| --- | --- |
| Blue | Starting up. Stuck on blue means a crash or reboot loop during start-up. |
| Off | Ready and idle |
| Green blips | One short blip per valid command frame |
| Red | A TMC2209 isn't responding or is being reconfigured; motors are held off |
| Yellow (red + green) | Commands are arriving, but a driver is down |

Logs, including the reason a driver is down, are printed on the USB serial console (`idf.py monitor`).

---

## Troubleshooting

- **Solid red, log says `not ready: ESP_ERR_TIMEOUT`.** The TMC UART isn't working. Check the 1 kΩ resistor on TX, that RX goes straight to `PDN_UART`, that the drivers have logic power (VIO), and that the MS1/MS2 addresses are as listed above.
- **`readback mismatch` warning.** A driver answered, but the settings didn't stick. This is usually electrical noise on the shared bus or an address conflict.
- **Green blips but the robot doesn't move.** Check that VM is powered and that EN is wired. Look for `TMC2209 down` in the log.
- **No green blips.** The command frames are invalid or aren't arriving. Check the baud rate, that the host's TX goes to GPIO12, the common ground, and the CRC (test with the Python example above).
- **Robot goes backwards or spins instead of driving straight.** Change the `invert` flags in `tmc_info[]`.
- **Motors stall or skip at speed.** Lower `MAX_STEPS_PER_SEC` and/or `MAX_ACCEL`, raise `TMC_RMS_CURRENT` (within your motor's rating), or use spreadCycle.
