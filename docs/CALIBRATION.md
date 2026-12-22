# Calibration and line color

Analog mode is default. With the robot stopped, send CAL. For eight seconds, manually slide the sensor array so **every** channel sees both the line and background at actual ride height. Motors remain disabled. Every ADC channel must span at least MIN_CAL_SPAN (180 raw 12-bit counts). A failed calibration keeps any previous valid values. Successful calibration is stored in ESP32 Preferences (NVS), with version and checksum validation on boot. It is loaded automatically; change lighting or track material? Recalibrate.

Then set BLACKLEVEL HIGH if RAW shows larger counts on black than white, or BLACKLEVEL LOW for the opposite. Set TRACK BLACK for black line on white background or TRACK WHITE for the reverse. The same per-channel normalization works for both if both colors were sampled. These commands change RAM only; edit config defaults to retain after reboot. The raw reading alone does not tell whether the surface is black for every module.

RAW displays sensor values (left to right), active mask and estimated position. On a centered narrow line expect center active (mask hex 04), near zero error, and visible=1. On line-free background expect mask 00 and visible=0. Multi-sensor lines can be valid. Bright reflections/ambient light, mounting heights, unequal channels and supply noise can cause false readings.

In digital-only mode no min/max calibration is meaningful: use the onboard comparators, check stable RAW bits over both materials, configure BLACKLEVEL and TRACK. Use slower speed because five binary samples have much coarser position resolution.

Thresholds, smoothing coefficient, noise floor and minimum calibration range are configurable in include/config.hpp. Keep hysteresis ACTIVE_OFF lower than ACTIVE_ON; retest all pattern detections after changing thresholds.
