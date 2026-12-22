# Testing and race validation

## Automated checks

Run `make check`. The portable native unit tests exercise:
- Invalid and valid calibration, analog/digital normalized position, black/white inversion, line loss and edge/wide-junction detection.
- P response, first-sample derivative behavior, derivative damping sign, integral bound and saturation anti-windup.
- PWM differential preservation, acceleration/deceleration and reversal through zero.
- Lost-line search direction, reacquisition, timeout fault and loop overrun.
- All five junction policies, timeouts, minimum turn times and corner detection.
- Curve-dependent reduction and timestamp wraparound.
- Simplified second-order steering model: filtered PD reduces synthetic overshoot from 0.688 to 0.569 normalized units with the modeled dynamics; this is NOT measured performance.
- Mock firmware integration: motor disabled boot, calibration persistence, centered start, serial stop, scheduling fault, button stop and held-button behavior.

GitHub Actions will run both native and PlatformIO firmware jobs when published. The native hardware fake only verifies glue logic using the declared APIs, not real ADC/PWM timing or the true Arduino toolchain. The development environment had a native compiler but not the ESP32 toolchain; firmware compilation has **not** been verified locally.

## Hardware acceptance plan (not yet performed)

Use safe motor power, a clear area and a cutoff. Start in TEST profile with wheels raised, then on a short track.

| Scenario | Acceptance observation |
| --- | --- |
| Boot/reset | Motor driver standby; no uncommanded movement |
| Calibration | Each channel sees both colors; insufficient sweep rejected |
| Polarity | Both track colors follow in correct direction after selection |
| Straight | Centered line, low steady error, no sustained oscillation |
| S-curve | Smooth correction, reduced curve PWM, limited overshoot |
| Right-angle turn each way | Slows, pivots toward line, reacquires without spin out |
| Brief gap | Search last known side, then alternate if needed; recovery is bounded |
| Long gap | STBY goes low on timeout; manual restart required |
| Cross / T / U-turn | Test each chosen policy individually; reject false detections |
| Button and serial STOP | STBY goes low promptly, held button does not rearm |
| Loop delay/reset | Timeout faults after loop resumes; reset disables STBY |
| Repeat laps | Track times, successful laps, maximum overshoot and battery condition |

Stop if motor stalls, driver overheats, sensor input levels are unsafe, or the robot loses control. The code does not monitor current, temperature or battery voltage. Fault shutdown via STBY is software-controlled; use an external power cutoff.

## Competition readiness

Before entering, read the actual competition rules (track geometry, timing, markers and line colors). Confirm junction strategy and mechanical rules. Run multiple successful laps at low speed, then increment speed. Record measured lap time and error from video/telemetry. A fixed junction policy is not route planning. U-turn timings vary with wheelbase, friction, voltage and motors; tune per chassis. Race validation is an empirical requirement, not guaranteed by the code.
