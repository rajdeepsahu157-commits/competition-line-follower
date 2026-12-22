# PID tuning and overshoot reduction

## Meaning of the gains

Sensor weights are [-1, -0.5, 0, 0.5, 1] from far left to far right. Position is the weighted mean of calibrated line strength after subtracting a noise floor. The target is zero. We define error as the observed position (line right = positive). Correction increases left PWM and decreases right PWM, turning the robot right when both motors are correctly wired.

At each measured sample duration dt (seconds):

- P = Kp × error.
- I accumulates Ki × error × dt, limited to ±integralLimit; conditional integration freezes growth into actuator saturation and permits unwinding.
- Raw derivative = (error - previousError)/dt. A first-order filter with time constant dTau (25 ms default) reduces noise; D = Kd × filtered derivative. First sample derivative = 0 after reset.
- Correction = clamp(P + I + D, ±turnLimit).
- Base target decreases with absolute error and filtered error rate, bounded by minPwm/maxPwm. Mixer reduces forward throttle when steering requires headroom, preserving differential steering within ±255.
- The motor command is then trimmed and slew limited. Direction changes go through zero. PID state resets on state transitions.

Kp units are PWM/error, Ki PWM/(error·s), Kd PWM·s/error. Gains from examples using raw error e.g. 0–4000, millisecond-based terms, or different loop rates are not transferable as numeric values.

## Recommended procedure

1. Mechanically align the chassis, sensor bar and wheels. Validate raw readings and calibration. Set profile TEST and verify steering sign.
2. Start with low speed and `GAINS 35 0 0`. If this does not move reliably, stop and adjust minPwm/maxPwm in config for your motors; never compensate by blindly maximizing Kp.
3. Increase Kp gradually in short runs until it follows curves but begins to zigzag. Reduce Kp slightly if oscillation is sustained.
4. Add Kd slowly (for example 0.1–0.3 per experiment, not universal). Observe response after corners. Too little D gives overshoot; too much can cause steering chatter or delayed response, especially on coarse digital outputs. Tune dTau if required.
5. Leave Ki=0 initially. Add a small Ki only if a consistent offset persists after left/right trim, sensor/alignment checks and tire checks. Check it does not cause persistent correction after leaving curves.
6. Adjust curveSlow/rateSlow and minPwm so the robot actually slows in demanding sections. Increase maxPwm in small increments only after repeatable successful runs.
7. If the robot leaves the line at a 90° turn, tune edgeDebounceMs, pivotPwm, turnMinMs, turnMaxMs and braking rate on the actual surface. U-turns at a wide junction use uTurnMinMs and a timed pivot; this is not a measured 180° angle.
8. Select a junction policy appropriate to the competition. Never assume all wide marks mean finish. Record repeat runs and telemetry; adjust one parameter at a time.

Defaults in TEST: Kp=85, Ki=0, Kd=0.85, maxPWM=140, minPWM=70. These are starting hypotheses, not validated constants. RACE changes speed/limits, not gain physics; select profile first and then set gains.

## Overshoot, oscillation and troubleshooting

| Observation | Likely adjustment to test |
| --- | --- |
| Repeated left/right weave | Lower Kp; cautiously increase filtered Kd; lower speed |
| Leaves curve outward | Reduce speed earlier (higher curveSlow/rateSlow), check sensor placement |
| Noisy steering | Increase derivative filter time slightly; check ADC noise / lighting; lower Kd |
| Persistent offset | Align sensors, verify wheel friction and trim; consider a little Ki |
| Slow to reacquire | Check polarity and thresholds; tune pivot/search PWM and timeout within safe limits |
| Motor too weak to start | Check battery, driver current range and friction; tune minimum PWM safely |
| Inconsistent turning | Control surface and lighting; wheel slip, supply sag and open-loop PWM affect timing |

No encoder means actual wheel speed and heading are unavailable. PWM does not equal RPM. Sensor bar lookahead only provides local preview; this is not track-map feedforward. Conditional integration uses the pre-trim steering limit; actual motor slew, load and trim can still cause saturation not visible to PID.

## Telemetry

Enable TELEM ON and capture output (20 Hz maximum). Columns: ms,state,mask_hex,error,p,i,d,correction,left_pwm,right_pwm,reason. Ignore non-CSV console lines. Compare several identical passes at the same speed and battery condition. Analyze with:

```sh
python tools/analyze_telemetry.py capture.csv
```

Watch absolute tracking error, crossing oscillations, correction saturation, time out of TRACK, and faults. Log physically measured lap time and successful laps separately; telemetry is not direct position truth and has limited rate.
