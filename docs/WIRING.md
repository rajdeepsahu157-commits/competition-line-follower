# Wiring and electrical bring-up

The default target is a **classic** ESP32 DevKit board exposing SVP/GPIO36 and SVN/GPIO39. If your board does not expose a listed pin, change the pin definitions and verify ADC1 inputs are available. GPIO34/35/36/39 are input-only and do not have internal pull-ups. GPIO labels below are chip GPIO numbers, not header position.

## Sensor array (viewed from behind the robot, facing forward)

| Sensor | Default ESP32 pin | Pin label on some boards |
| --- | --- | --- |
| Far left S0 | GPIO36 | VP / SVP |
| Left S1 | GPIO39 | VN / SVN |
| Center S2 | GPIO34 | D34 |
| Right S3 | GPIO35 | D35 |
| Far right S4 | GPIO32 | D32 |
| GND | GND | GND |
| VCC | As rated for your actual IR board | See module datasheet |

Analog sensors: connect the five **analog outputs** (AO) to these pins. Use a 3.3 V-capable module or ensure output voltages stay within ESP32 input/ADC limits, even if the sensor board needs 5 V supply. Do not assume a module powered at 5 V has safe 3.3 V outputs; test with meter/scope first and use suitable voltage division/level shifting if needed. Verify calibration readings are not saturating. Use the ADC1 pins listed, not ADC2.

Digital-only sensors: set `DIGITAL_SENSOR=true` in config. If outputs are open collector, provide the correct external 3.3 V pull-ups (the input-only pins cannot pull up internally). If DO outputs swing to 5 V, level shift appropriately. Adjust each onboard trimmer while viewing RAW. Digital sensing is lower resolution, and may need lower speed/gains.

## Motor driver

| TB6612FNG pin | ESP32 connection |
| --- | --- |
| VCC (logic) | 3.3 V |
| VM (motor) | Correct rated motor supply, independent of ESP32 regulator |
| GND / PGND | Common power and ESP32 ground |
| AIN1 | GPIO25 |
| AIN2 | GPIO26 |
| PWMA | GPIO27 |
| BIN1 | GPIO14 |
| BIN2 | GPIO13 |
| PWMB | GPIO23 |
| STBY | GPIO22 plus external 10 kΩ pull-down to GND (unless module already provides appropriate pull-down) |
| AO1 / AO2 | Left brushed motor |
| BO1 / BO2 | Right brushed motor |

Start/stop: normally-open switch between GPIO21 and GND. Firmware uses internal pull-up. Mount so it is accessible; use a separate physical motor-power kill switch. This input is a momentary start/stop, not a maintained emergency-stop circuit.

```text
Motor-rated supply + ---- switch/fuse ---- TB6612 VM
Motor-rated supply - --------------------- TB6612 GND ---- ESP32 GND ---- IR GND
ESP32 regulated 3V3 ---------------------- TB6612 VCC
ESP32 GPIO22 ----------------------------- STBY -- 10k -- GND
ESP32 GPIO25/26/27 ----------------------- AIN1/AIN2/PWMA --- A outputs --- left motor
ESP32 GPIO14/13/23 ----------------------- BIN1/BIN2/PWMB --- B outputs --- right motor
ESP32 GPIO21 ----------------------------- momentary button --- GND
IR outs L/CL/C/CR/R ---------------------- 36/39/34/35/32 (3.3 V-safe levels)
```

Power: use a regulated supply suitable for your specific ESP32 board. Do not connect raw motor battery voltage to ESP32 3V3 or an unverified VIN. Size battery/regulator and wiring to motor stall current; use an appropriate fuse, switch, and protection for the battery chemistry. The driver operating range and allowable current depend on supply, cooling and duty cycle. Never design from absolute maximum or single-pulse ratings. Add decoupling close to VM and VCC (follow module/datasheet guidance), keep motor wires short/twisted, and route sensor wires away from motors.

## Bring-up checklist

1. Switch off motor supply, inspect shorts, confirm ground, sensor output limits and supply polarities.
2. Confirm STBY is low after power-on/reset and no movement happens before START.
3. With wheels clear of the ground, calibrate the array and check RAW values for both colors.
4. Place a test stripe under the middle sensor; start in TEST. Both motors should propel forward if raised. If one direction is wrong, power off and swap its wires or set INVERT_LEFT/RIGHT. Do not fix motor orientation by changing PID signs.
5. Move the line toward the right side of array: left intended PWM should increase relative to right. If inverted, verify physical sensor order and colors.
6. Press button or send STOP: STBY low. Deliberately remove the stripe and verify the robot stops after bounded recovery. Recheck at lowest safe speed on the track.

Resources: [Espressif ESP32 GPIO reference](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/gpio.html), [Toshiba TB6612FNG datasheet](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG), [Arduino ESP32 API migration guide](https://docs.espressif.com/projects/arduino-esp32/en/latest/migration_guides/2.x_to_3.0.html).
