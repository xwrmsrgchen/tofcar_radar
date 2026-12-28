# TOFCar

### ESP32 BLE Rover with Browser Joystick and Switchable ToF / Ultrasonic Radar

![ESP32](https://img.shields.io/badge/MCU-ESP32-E7352C)
![Arduino](https://img.shields.io/badge/Firmware-Arduino%20C%2B%2B-00979D)
![Web Bluetooth](https://img.shields.io/badge/Control-Web%20Bluetooth-2C7BE5)
![License](https://img.shields.io/badge/License-MIT-2ea44f)

A two-wheeled robot driven from a phone browser over Bluetooth Low Energy. An SG90 pan servo sweeps either a **VL53L1X time-of-flight sensor** or an **HC-SR04 ultrasonic sensor** across the front sector. Range samples stream back to the browser, which draws each bearing as a translucent, fading fan-shaped radar region.

Motor control, fail-safe logic, servo scanning and sensor acquisition run concurrently on one ESP32 without blocking each other.

> Manual teleoperation with a front-sector range display. Not a 360° mapping LiDAR or an autonomous navigation stack.

## Features

- **Two-way BLE GATT link:** compact binary control packets with sequence numbers and XOR checksums; heartbeat and radar notifications.
- **Browser control app:** dependency-free HTML/Canvas UI with a shaped virtual joystick, separate throttle/steering limits and emergency stop.
- **Dual ranging modes:** switch between VL53L1X ToF and HC-SR04 ultrasonic from the phone; the firmware restarts the sweep with the selected sensor.
- **Non-blocking scanning:** ToF uses fresh one-shot measurements after the servo settles; ultrasonic echo width is timestamped by a GPIO interrupt.
- **Fail-safe driving:** a 350 ms command watchdog, BLE disconnect cut-off and emergency-stop flag immediately remove motor output.
- **Fan-shaped radar:** each return fills a sector from the rover to the measured range, with a bright outer arc and 15 s fade.

## System Overview

```mermaid
flowchart LR
    Phone["Phone browser<br/>Web Bluetooth + Canvas"] -- "0xAA joystick/control packets" --> ESP["ESP32<br/>Arduino C++"]
    ESP -- "0x55 heartbeat / 0x52 ToF / 0x53 ultrasonic" --> Phone
    ESP -- "PWM + direction" --> L298N["L298N"] --> Motors["2 x TT motors"]
    ESP -- "50 Hz servo PWM" --> Servo["SG90 pan servo"]
    Servo -. sweep .-> ToF["VL53L1X"]
    Servo -. sweep .-> US["HC-SR04"]
    ToF -- "I2C" --> ESP
    ESP -- "Trig / Echo interrupt" --> US
```

## Hardware

| Part | Role |
|---|---|
| ESP32-WROOM-32 Type-C dev board | BLE, PWM, I²C and interrupt host |
| L298N dual H-bridge | TT motor driver |
| 2 × TT DC gearmotors + chassis | Differential drive |
| SG90 micro servo | Rotates the active sensor |
| VL53L1X module | Optical ToF ranging (~1–2 m practical indoor range) |
| HC-SR04 module | Ultrasonic ranging (nominally 2 cm–4 m) |
| 5 V / 2 A UBEC + 470–1000 µF capacitor | Stable servo/sensor rail |
| Battery pack + USB power bank | Motor/servo power and isolated ESP32 supply |

### Pin Map

| ESP32 | Connects to | Use |
|---|---|---|
| GPIO23, 19, 18 | L298N ENA, IN1, IN2 | Left motor PWM/direction |
| GPIO17, 16, 4 | L298N ENB, IN3, IN4 | Right motor PWM/direction |
| GPIO5 | SG90 signal | 50 Hz servo control |
| GPIO21, 22 | VL53L1X SDA, SCL | I²C bus |
| GPIO2 | HC-SR04 Trig | 10 µs trigger output |
| GPIO15 | HC-SR04 Echo through divider | Echo pulse input/interrupt |
| 3V3 / GND | VL53L1X VCC/GND | Sensor supply |
| GND | L298N, servo/UBEC, sensors | Common ground |

Remove the L298N `ENA` and `ENB` jumpers. Leave the L298N onboard `+5V` unconnected to other devices. ESP32 is powered from USB; all supplies share ground only.

### HC-SR04 Voltage Note

A standard HC-SR04 needs 5 V and outputs a 5 V Echo pulse. Use a divider before GPIO15:

```text
Echo ──1 kΩ──┬── GPIO15
             │
           2 kΩ
             │
            GND
```

The prototype uses a wide-voltage module directly at 3.3 V, so a divider is not required in that configuration. GPIO2/GPIO15 are strapping pins but idle low here; disconnect the ultrasonic module if flashing ever fails.

## Repository Layout

```text
tofcar_radar/
├── tofcar_radar.ino   # ESP32 firmware
├── index.html         # Phone controller + radar
├── README.md
├── LICENSE
└── .gitignore
```

## Quick Start

### Firmware

1. Install Arduino IDE, the Espressif ESP32 board package and the **VL53L1X** library by **Pololu**.
2. Open `tofcar_radar.ino`, select an ESP32 Dev Module and upload.
3. Tested with Arduino-ESP32 2.0.4 and Pololu VL53L1X 1.3.1; LEDC wrappers support the 2.x/3.x APIs.

### Phone UI

Web Bluetooth needs HTTPS and an Android browser such as Chrome; iOS Safari is not supported.

1. Publish this repository with GitHub Pages from the branch root.
2. Open `https://<username>.github.io/tofcar_radar/` on Android Chrome.
3. Tap **Connect**, choose **ToFCar**, then select **Laser ToF** or **Ultrasonic**.
4. Push the joystick up/down to drive and left/right to steer. Release to stop. **E-STOP** cuts output; move the joystick again to resume.

Raise the wheels for the first test and verify forward/left/right directions before driving.

## Communication Protocol

Service and characteristics use Nordic UART UUIDs:

```text
Service  6e400001-b5a3-f393-e0a9-e50e24dcca9e
RX write 6e400002-b5a3-f393-e0a9-e50e24dcca9e  (phone -> ESP32)
TX notify 6e400003-b5a3-f393-e0a9-e50e24dcca9e (ESP32 -> phone)
```

**Control packet (phone -> ESP32, 6 bytes):**

```text
[0xAA, seq, throttle(int8), turn(int8), flags, xor of bytes 0-4]
```

- `throttle`: -100..100, positive = forward.
- `turn`: -100..100, positive = right.
- `flags` bit0 = emergency stop; bit1 = sensor (0 = ToF, 1 = ultrasonic).
- Sent every 50 ms; also acts as a keep-alive.

**Heartbeat (ESP32 -> phone, 3 bytes):**

```text
[0x55, seq, status]   // bit0 = online, bit1 = ultrasonic active
```

**Radar sample (ESP32 -> phone, 6 bytes):**

```text
[header, seq, angle, dist_lo, dist_hi, xor of bytes 0-4]
```

- `header`: `0x52` = VL53L1X, `0x53` = HC-SR04.
- `angle`: logical bearing, 90 = straight ahead. Valid range: 30..150.
- `distance`: millimetres, little-endian uint16. `0xFFFF` = invalid/timeout.

The page ignores packets from the sensor that is not currently selected.

## Key Implementation Details

### Motor control

`left = throttle + turn`, `right = throttle - turn`, clamped to ±100%. Both mounted motors are direction-inverted in the prototype, so the parser negates throttle but leaves steering unchanged. Speed maps to 8-bit PWM at 1 kHz with minimum-duty compensation and slew-rate limits. Link loss, watchdog expiry or E-STOP sets both speed targets to zero immediately.

### Radar scanner

The servo visits 30°–150° in 10° steps and ping-pongs. After each move the loop waits 180 ms for settling before triggering a measurement:

- **ToF:** starts a non-blocking single-shot VL53L1X measurement, polls `dataReady()` every 5 ms, accepts only `RangeValid` results and times out after 1200 ms.
- **Ultrasonic:** sends a 10 µs Trigger pulse; an Echo edge interrupt measures pulse width. Valid echo pulses are converted to millimetres and time out after 45 ms without a complete pulse.

The SG90 turns left for increasing pulse angle, so firmware mirrors output as `physical = 180 - logical`. The logical angle is what reaches the radar display.

### Browser app

Joystick input uses a 10% deadzone, 1.4 exponent and output caps of 70% throttle and 45% steering. Each received range is stored by bearing. The canvas draws a filled sector ±8.5° (ToF) or ±7.5° (ultrasonic) to the measured radius, with a bright range arc. ToF uses a 2.0 m display scale with 0.5 m rings (teal); ultrasonic uses 4.0 m with 1 m rings (amber).

### Ultrasonic calibration

The physical formula is `mm = echo_us × 0.343 / 2`. The current wide-voltage module, powered at 3.3 V, produced unusually short pulses; three measured points (940 µs→200 mm, 1800 µs→400 mm, 3500 µs→800 mm) were fitted as:

```cpp
mm = echo_us * 0.2345f - 21.1f;
```

This is **prototype-specific provisional calibration**. Recheck with a stable 5 V supply and resistor divider, then restore and validate the physical formula. A standalone `pulseIn` diagnostic was used to capture the calibration points.

## Tuning Constants

| Location | Constant | Effect |
|---|---|---|
| Firmware | `MAX_DUTY`, `MIN_DRIVE_DUTY` | Top speed / stiction compensation |
| Firmware | `THR_RAMP`, `TURN_RAMP` | Acceleration smoothing |
| Firmware | `WATCHDOG_MS` | Command-loss timeout |
| Firmware | `SERVO_REVERSED`, `SERVO_TRIM_DEG` | Radar orientation calibration |
| Firmware | `TIMING_BUDGET_US` | ToF photons vs scan speed |
| Firmware | `US_CAL_SLOPE_MM_PER_US`, `US_CAL_OFFSET_MM` | Ultrasonic calibration |
| HTML | `JOY_DEADZONE`, `JOY_EXPO` | Joystick feel |
| HTML | `MAX_THROTTLE`, `MAX_TURN` | Command limits |
| HTML | `SENSORS.*.maxRange`, `.ringStep`, `.halfAngle` | Radar scale and fan width |

## Status and Limitations

Working prototype: PWM motor drive and differential steering, phone joystick, BLE heartbeat/radar notifications, ToF sweep and fan display have been exercised. HC-SR04 capture and browser sensor switching compile/run in checks but still need full bench validation; calibration is provisional. No formal latency or accuracy benchmarks are claimed yet.

- **Not LiDAR:** VL53L1X is single-point, sensitive to reflectivity/ambient IR and reliable mainly around 1–2 m indoors. The 2 m radius is a display scale.
- **Ultrasonic trade-offs:** independent of color but wide-beam, slower, +/- centimeter accuracy, and poor on soft/angled targets.
- **Hardware limits:** SG90 plastic gears, L298N voltage drop/heating, AA sag; upgrade path is a protected 2S Li-ion pack, fuse and a MOSFET driver such as TB6612FNG.
- **Open-loop drive:** no wheel encoders or autonomous obstacle avoidance yet.
- **Prototype safety:** the original build omitted a fuse. Add overcurrent protection and strain relief before rebuilding.
