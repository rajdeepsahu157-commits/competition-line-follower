# Competition Line Follower Robot

This C++ firmware uses PID steering to follow black or white lines with a **classic ESP32 DevKit**, a **5-channel IR sensor array** and a **TB6612FNG motor driver** driving two brushed DC motors. It runs without wheel encoders. Analog sensors are the default. For a digital-only array, set `DIGITAL_SENSOR=true` in `include/config.hpp` before building.

The firmware includes adaptive speed control, derivative filtering to reduce overshoot, and timed recovery when the robot loses the line. **Physical track testing and ESP32 build verification are still required.**

## Features

- Time-aware PID (Kp, Ki, Kd), derivative-on-error low-pass filter, integral clamp and conditional anti-windup.
- Weighted normalized sensor centroid, calibration per channel with ESP32 NVS persistence, analog filtering and threshold hysteresis.
- Configurable black-on-white / white-on-black tracks; AO and DO sensor modules supported via a build setting.
- 200 Hz nominal control loop, curve/error-rate-dependent speed reduction, steering headroom, acceleration/deceleration limiting and zero-before-reverse motor commands.
- Sharp corner/edge recognition, directional lost-line search with bounded timeout and stable center reacquisition.
- Wide-junction detection with selectable straight, left, right, U-turn or stop behavior.
- Test/race PWM profiles, left/right PWM trim, serial tuning and 20 Hz maximum CSV telemetry.
- Stopped-at-boot, explicit centered-line start, momentary start/stop button, software control-loop overrun and recovery fault shutdown.
- Portable controller unit tests, mock firmware integration test and a GitHub Actions workflow for native tests and ESP32 compilation.

**Not included:** encoders, true wheel RPM regulation, automatic course mapping, physical speed/angle estimation, automatic PID optimization, a dedicated hardware watchdog, or obstacle sensing. Sharp turns and intersections are timed/sensor heuristics; a five-sensor array cannot unambiguously identify every junction, finish marker, gap or U-turn. Configure the rules for the particular contest.

## Hardware

| Part | Specification |
| --- | --- |
| MCU | Classic ESP32 DevKit / ESP32-WROOM (not S2/S3/C3) |
| Sensors | Five-channel reflectance IR array, analog outputs preferred; digital-only optional |
| Driver | TB6612FNG, two brushed DC geared motors |
| Start/stop | Momentary normally-open button |
| Power | Regulated ESP32-compatible supply, motor supply sized for motor/driver ratings, common ground, physical power cutoff |

Read [wiring and bring-up](docs/WIRING.md) before connecting power. Confirm your IR board's exact supply/output voltage; ESP32 pins must not receive 5 V. No motor current is supplied through the ESP32.

## Quick start

1. Install VS Code + PlatformIO extension, or install PlatformIO Core (`python -m pip install platformio`).
2. Open this folder (with `platformio.ini`), edit `include/config.hpp` for sensor output type and motor direction, and wire according to the guide.
3. Compile and upload:

   ```bash
   pio run
   pio run -t upload
   pio device monitor -b 115200
   ```

   PlatformIO's `esp32dev` environment pins the platform to 6.9.0 to use Arduino-ESP32 2.x LEDC APIs. Do not upgrade to Arduino core 3.x without porting the motor driver.
4. With wheels raised and motor power safely controlled, verify left/right directions, and ensure the button and STOP disable the driver. Use the **TEST** profile.
5. For analog sensors send `CAL` and manually move the array across both colors for eight seconds (every channel must see both surfaces). The driver remains in standby. For DO boards, set `DIGITAL_SENSOR=true` before building, adjust module comparator thresholds by hand, and skip CAL.
6. Use `RAW` on each color; if raw values on black are lower than on white, send `BLACKLEVEL LOW`; otherwise `BLACKLEVEL HIGH`.
7. Choose `TRACK BLACK` or `TRACK WHITE`. Set robot on the line with center sensor active. Send `START` or press the start button. Send `STOP` or press again to stop. Reposition before restarting.
8. Tune in short, low-PWM sessions, then increase speed. Read [PID tuning](docs/PID_TUNING.md) and [testing](docs/TESTING.md).

## Serial console

115200 baud, newline ending. Commands are uppercase. Settings other than analog calibration are RAM-only; persist a tuned setup by editing configuration and rebuilding. Profile selection replaces gains, trims and junction policy, so set profile first. While running only STOP and TELEM ON/OFF are acted on.

| Command | Effect |
| --- | --- |
| `HELP`, `STATUS`, `RAW` | Help, parameters/fault, raw sensor readings and active mask |
| `CAL` | 8-second motor-disabled calibration; valid minima/maxima saved |
| `START`, `STOP` | Arm if centered and ready; stop immediately (standby) |
| `TRACK BLACK`, `TRACK WHITE` | Select line color |
| `BLACKLEVEL HIGH`, `BLACKLEVEL LOW` | Select whether raw readings on black are greater or lower |
| `PROFILE TEST`, `PROFILE RACE` | Load predefined PWM and control limits |
| `GAINS 85 0 0.85` | Kp, Ki, Kd in time-aware normalized units |
| `TRIM 1.0 0.95` | Left/right PWM multipliers (0.5–1.5) |
| `JUNCTION STRAIGHT`, `JUNCTION LEFT`, `JUNCTION RIGHT`, `JUNCTION UTURN`, `JUNCTION STOP` | Policy applied to every detected wide junction |
| `TELEM ON`, `TELEM OFF` | CSV telemetry (best-effort, dropped when serial buffer is full) |

Telemetry fields: `ms,state,mask_hex,error,p,i,d,correction,left_pwm,right_pwm,reason`. PWM columns are signed slew-limited commands, **not measured speeds**. Capture serial output to a file and use `python tools/analyze_telemetry.py capture.csv`. Configuration/fault status is available after stopping.

## Architecture

```mermaid
flowchart LR
  A[5 IR sensors] --> B[Per-channel normalization]
  B --> C[Centroid + confidence + pattern]
  C --> D{Track state}
  D -->|Line| E[Filtered PID + adaptive speed]
  D -->|Turn / junction / loss| F[Bounded maneuver controller]
  E --> G[PWM mixer + slew]
  F --> G
  G --> H[TB6612FNG]
  H --> I[Left and right motors]
  D -->|Fault / stop| J[Disable STBY]
```

```text
include/
  config.hpp       Hardware pinout, calibration/sampling constants, profiles
  sensors.hpp      Calibrated analog or digital line estimation
  pid.hpp          Time-aware filtered PID with anti-windup
  motion.hpp       Differential PWM mixing, trim, slew limiting
  controller.hpp   Tracking/recovery/junction state machine
src/main.cpp        ESP32 GPIO, PWM, NVS, serial, button, loop
tests/              Native controller + mock firmware integration tests
tools/              Telemetry analysis utility
docs/               Wiring, control tuning, calibration, test and race guides
.github/workflows/  Native tests + firmware compilation
```

## Tests

On Linux/macOS or Windows using WSL/MinGW with make and a C++11 compiler:

```bash
make check
```

The core tests and mock firmware integration were executed in development. The mock adapter does not simulate electrical behavior; the real ESP32 build and physical testing remain required. GitHub Actions includes a separate actual firmware build job.

## Safety and limitations

Test with raised wheels at first and use a physical motor-power disconnect. The software stop lowers STBY (coast/standby), **not a guaranteed instantaneous mechanical stop**. A firmware hang can leave a previous PWM command active until reset or external cutoff, and a 5-channel array cannot detect all track ambiguity. No encoders means PWM is open loop and trim only compensates approximately. Never push motor/driver beyond rated voltage/current.

License: MIT; see [LICENSE](LICENSE).
