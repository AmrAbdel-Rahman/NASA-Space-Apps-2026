# Autonomous Solar Rover: NASA Space Apps Ottawa 2026, Hardware Challenge

Firmware and test sketches for our rover entry. The rover waits sealed inside a dark lander, drives out on its own when the door opens, deploys two solar panels, detects a dust storm from the light level, folds its panels to survive it, shakes the sand off, and redeploys. No operator input after power-on.

The storm detection uses NASA's own measure of dust storms, atmospheric optical depth (tau), with thresholds taken from the Opportunity rover's 2018 global dust storm.

**Team:** Grace, Peter, Angela, Amr, Zach, Korhan

---

## Contents

- [The challenge](#the-challenge)
- [Repository layout](#repository-layout)
- [Hardware and pin map](#hardware-and-pin-map)
- [Toolchain and upload setup](#toolchain-and-upload-setup)
- [Firmware architecture](#firmware-architecture)
- [NASA data: dust opacity (tau)](#nasa-data-dust-opacity-tau)
- [Test sketches](#test-sketches)
- [Issues we hit and how we fixed them](#issues-we-hit-and-how-we-fixed-them)
- [Tuning guide](#tuning-guide)

---

## The challenge

SpaceApps Ottawa 2026 Hardware Challenge (full rules in the competitor package PDF):

1. The rover starts inside a closed, dark lander (fits 180 x 180 x 100 mm).
2. The lander door drops into a ramp (about 5 s to open). The rover must exit by itself.
3. It deploys its solar panels.
4. A simulated dust storm: lights dim over 10 s, stay dark for 15 s, then 45 s of sand and small rocks dropped on the model with a fan blowing.
5. Two minutes of operation time, then a top-down photo scores how much panel area is exposed. Panels left closed or covered in sand score poorly.

Our approach: fold the panels during the storm so sand doesn't pile into the mechanism, then clean and reopen them once the light returns.

---

## Repository layout

```
firmware/
  rover_firmware/rover_firmware.ino      main competition firmware
tests/
  blink/                                 board + upload sanity check (on-board LED)
  dc_motors_test_working/                DC motors and direction
  servo_angle_test/                      servo end positions
  servo_smooth_motion/                   teammate's non-blocking sweep (Servo library)
  light_servo_test/                      photosensors + servos together
  photosensor_test/                      photosensor wiring, LED blink speed
```

The Arduino IDE needs each `.ino` inside a folder with the same name, so keep that structure when moving files.

---

## Hardware and pin map

| Part | Notes |
|---|---|
| STM32F103C8T6 "Blue Pill" | Maple / STM32duino USB bootloader (`1eaf:0003` in upload mode) |
| TB6612FNG motor driver | drives the 2 DC motors; wired per the [hackaday STM32 + TB6612 diagram](https://hackaday.io/project/178310), encoders and alarm unused |
| 2 DC motors | motor A = front wheels (wired reversed, flipped in code), motor B = back wheels |
| 2 MS18 9g positional servos | one per panel, 0 to 180 deg |
| 4 GL5516 photoresistors | mounted at angles so sand slides off |
| 1 digital IR module (OUT/VCC/GND) | front facing, sees the closed lander door. Output LOW = object |
| 4 x AA battery pack | ~6 V, powers everything |

| Signal | Pin | | Signal | Pin |
|---|---|---|---|---|
| PWMA (front speed) | PA3 | | Photosensor 1 | PA4 |
| AIN1 | PA1 | | Photosensor 2 | PA5 |
| AIN2 | PA2 | | Photosensor 3 | PA6 |
| PWMB (back speed) | PA0 | | Photosensor 4 | PA7 |
| BIN1 | PC14 | | Servo 1 | PB6 |
| BIN2 | PC13 (also the on-board LED) | | Servo 2 | PB7 |
| STBY | PC15 | | Front IR | PB12 (5 V tolerant) |

**Photosensor wiring (each):** `3.3V -> LDR -> pin -> 10k -> GND`. The pin reads the middle of the divider: more light, higher reading. Use 3.3 V, not 5 V; PA4 to PA7 are not 5 V tolerant.

**Power:**
- Battery + goes to TB6612 VM, both servo red wires, and the Blue Pill 5V pin. All grounds are shared.
- Servos must be powered from the battery, not the Blue Pill's 3.3V/5V pins.
- **Never connect USB and the battery to the Blue Pill at the same time.** To test on USB, unplug the battery-to-5V wire and leave the battery powering motors and servos.
- Most Blue Pills use a 662K regulator rated 6 V max. Fresh AAs can read 6.2 to 6.4 V, so slightly used batteries are safer for the board.

---

## Toolchain and upload setup

Tested on Fedora with:

- Arduino IDE 1.8.19
- STMicroelectronics STM32 core 3.1.0 (Boards Manager URL: `https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json`)
- Tools menu: **Generic STM32F1 series**, board part **BluePill F103C8**, upload method **Maple DFU Bootloader 2.0**
- Both BOOT jumpers on 0

One-time Linux setup:

1. Add yourself to `dialout` (`sudo usermod -aG dialout $USER`), then log out and back in.
2. Create `platform.local.txt` next to `platform.txt` in `~/.arduino15/packages/STMicroelectronics/hardware/stm32/3.1.0/`:
   ```
   busybox=/usr/bin/env
   tools.maple_upload.upload.vid=1eaf
   tools.maple_upload.upload.pid=0003
   ```
3. Replace the IDE's bundled `dfu-util` 0.8 with Fedora's 0.11 (0.8 fails with `Cannot set alternate interface`):
   ```
   sudo dnf install -y dfu-util
   OLD=~/.arduino15/packages/STMicroelectronics/tools/STM32Tools/2.5.1/linux/x86_64/dfu-util
   mv "$OLD" "$OLD.old" && ln -s /usr/bin/dfu-util "$OLD"
   ```

Uploading:

- `Failed to open serial device` / `Could not automatically reset device` is expected (see the Serial issue below). It falls back to DFU.
- If every retry fails, press RESET on the board while the console says `Trying N more time(s)`.
- `Download done` means success; the "No DFU capable USB device" lines after it are harmless.

---

## Firmware architecture

`firmware/rover_firmware/rover_firmware.ino`, about 240 lines.

**Non-blocking state machine.** There is no `delay()` in the main loop. `loop()` runs thousands of times a second and each pass reads the sensors, updates tau, moves each servo at most 1 degree, runs the current state's logic, and updates the LED. Timed actions (a drive move, a pause) check `millis()` against when the state started. This lets the rover drive, move panels and watch for a storm at the same time, so a storm can interrupt a move instantly.

```
DEPLOYMENT
  WAIT_DARK     sealed in lander: 3 of 4 sensors below 70% of the power-on reading for 2 s
  WAIT_DOOR     light 25% above the lander level for 0.5 s, or the IR stops seeing the door
  DOOR_OPENING  wait 5 s for the ramp to finish opening
  DRIVE_OUT     drive forward 3.6 s
  OPEN_PANELS   sweep panels open, then record "normal light" (tau 0.5)

OPERATIONAL
  HEARTBEAT     +15 / -10 / +5 / -10 cm (nets to zero), 10 s pause, repeat. Shows the rover is alive.
                tau >= 3.0 for 2 s at any point -> SURVIVAL

SURVIVAL
  SURVIVAL_CLOSE  motors stop, motor driver to standby (STBY low), panels close slowly,
                  then servo pulses stop (servos go limp: no humming, lower power)
  SURVIVAL_WAIT   wait for tau < 2.0 for 2 s
  CLEAN           partial open / close x3 (30% faster, into the vibration zone), then full open
                  -> back to HEARTBEAT
```

**Key design points**

- **Servos on TIM4, not the Servo library.** The Servo library uses TIM2, which also generates the motor PWM on PA0/PA3. The firmware drives PB6/PB7 directly with a `HardwareTimer` on TIM4 at 50 Hz.
- **Slow panel moves.** Open and close sweep at 1 degree per 15 ms to avoid inertia loading the hinges. Only the cleaning shakes run faster (`SHAKE_SPEEDUP = 1.3`).
- **Passive cleaning.** The hardware team built a part that makes the panels vibrate near the closed position as they start to open. The firmware just cycles through that zone 3 times before opening fully.
- **Relative light thresholds.** Every threshold is a ratio of that sensor's own reference (power-on, lander, or post-deployment reading). The four LDRs read differently and the box and room are never perfectly dark or bright, so absolute values don't work.
- **Flicker tolerance.** `held()` ignores dropouts shorter than 0.4 s, so light leaking through gaps or a passing shadow doesn't reset the 2 s confirmation timers.
- **Door detection uses both sensors.** The IR reading is taken at the moment the lander is confirmed dark (door fully closed). After that, either light coming in or the IR losing the door starts the 5 s wait.
- **Settings block.** All pins, timings, thresholds, angles and speeds are constants at the top of the file. Nothing below it needs editing to tune the rover.

**LED feedback.** USB Serial doesn't work on our board (see below), so the on-board LED shows deployment progress. It shares PC13 with BIN2, so it is only used while the motor driver is in standby, and it stays off in the dark so it can't light the sensors.

| State | LED |
|---|---|
| Waiting for dark | short blip every 1 s = not dark yet; no blips = sees dark |
| Waiting for door | double blip every 2 s |
| Door detected | solid on for 5 s, then it drives |

`LED_DEBUG = true` blinks the state number in every state, but only after BIN2 is moved from PC13 to PB13 (one jumper, and set `PIN_BIN2 = PB13`).

---

## NASA data: dust opacity (tau)

NASA measures how much dust blocks the sun with **atmospheric optical depth, tau**. Higher tau means less sunlight at the surface.

- Opportunity's site normally saw **tau about 0.5**.
- In the planet-encircling storm of June 2018, tau reached about **10.8**. Opportunity's panels could not be stowed, it lost power, and its last contact was June 10, 2018. The mission was declared complete in February 2019.
- During recovery, NASA engineers estimated tau had to fall **below about 2.0** for the rover to recharge.

**How the rover uses it**

- Right after the panels open, the rover records each sensor's light as a clear Mars day: **tau = 0.5**.
- Each reading is converted to tau with the Beer-Lambert law, the same relation behind optical depth (light falls off as e^-tau):
  `tau = 0.5 + K * ln(normal_light / current_light)`
- The room storm only dims the lights, it doesn't block them like a real Martian storm. `K` scales the room onto Mars' range so that **70% of normal light = tau 3.0**.
- **Enter survival at tau >= 3.0** (our chosen threshold; there is no universal NASA survival value).
- **Exit survival at tau < 2.0**, NASA's recharge estimate for Opportunity (about 80% of normal light in our scaling). The gap between 3.0 and 2.0 also stops the rover flipping in and out of survival.
- Both must hold for 2 s.

**Dirt-tolerant sensor fusion.** Dirt or sand on a sensor can only make it read darker, so it can only push that sensor's tau up. The rover computes tau for all four sensors and uses the **second-lowest**. Up to two dirty sensors can't keep it stuck in survival, and one sensor catching a bright reflection can't block survival.

**Survival = low power.** Motors stop, the TB6612 goes to standby, and the servos stop receiving pulses once closed. Opportunity couldn't fold its panels; our rover does.

---

## Test sketches

Each was written to validate one subsystem before integrating it. All use the same pin map as the firmware.

| Sketch | What it validates | What to look for |
|---|---|---|
| `blink` | Board runs code after a DFU upload | LED blinks steadily after the bootloader's startup blinks. If not, the sketch isn't starting. |
| `dc_motors_test_working` | TB6612 wiring, both motors, direction | A fwd/back, B fwd/back, both, opposite, ramp. Both wheels should drive the rover forward on "forward". Motor A is reversed in code. Wheels lifted for the first run. |
| `servo_angle_test` | Servo pulse range, real end positions | 0 deg for 10 s, 180 deg for 10 s. LED off at 0, on at 180. Buzzing at an end = hitting the stop: adjust `SERVO_MIN_US` / `SERVO_MAX_US`. |
| `servo_smooth_motion` | Teammate's non-blocking sweep (1 deg / 15 ms) | Smooth deploy/stow. Uses the Servo library, so it can't run alongside motor PWM; the firmware ports the logic to TIM4. |
| `light_servo_test` | Photosensors + servos together, ratio-based dark detection | Servo 1 sweeps in light, servo 2 sweeps in dark (below 70% of the power-on level, back above 80%). LED blink speed follows brightness. |
| `photosensor_test` | All 4 LDR dividers | LED blinks fast in bright light, slow in the dark. Jumper 3.3V to PA4 for a quick check without sensors. |

---

## Issues we hit and how we fixed them

| Problem | Cause | Fix |
|---|---|---|
| Uploads failed with `Cannot set alternate interface`, even as root | IDE's bundled `dfu-util` 0.8 | Symlink to Fedora's `dfu-util` 0.11; press RESET during retries |
| `Failed to open serial device` on every upload; Port menu grayed out; no Serial Monitor | After the Maple bootloader hands over, the sketch's USB never enumerates (`lsusb` still shows `1eaf:0003`, `dmesg` shows `error -71`) | Not fixed. Pulling PA12 (USB D+) low at startup froze the sketch, so it was removed. We debug with the on-board LED instead |
| Photosensors read nothing / didn't react to covering | Wiring error in the divider | Rewired as `3.3V -> LDR -> pin -> 10k -> GND` |
| Front wheels spun backwards | Motor A wired reversed | Inverted in code (`INVERT_FRONT = true`) rather than rewiring |
| Servos would jitter or misbehave with motors running | Servo library and motor PWM both use TIM2 | Servos driven directly on TIM4 |
| Deployment never started during hand tests; storm never triggered | Thresholds assumed near-total darkness. A covered cup still let light in, and the room storm only dims | All thresholds made relative (lander < 70% of power-on, door +25%, tau scaled so 70% light = 3.0); flicker grace of 0.4 s |
| LED flicker fed back into the sensors | On-board LED (PC13 = BIN2) lit when the motors stopped, so the sensors saw it | LED kept off whenever motors are stopped; used only as short blips while not dark |
| Rover didn't fully clear the lander in the mock run | Loose wires snagged on the box, wheels lost traction | Drive-out increased 20% (3.0 s -> 3.6 s); wires to be secured, wheels getting more grip |
| Cleaning shakes too gentle | Shakes ran at the slow deployment speed | Shakes 30% faster (`SHAKE_SPEEDUP = 1.3`); full open/close stays slow |
| Servos hummed after closing in survival | Servo straining against its mechanical stop at 0 deg | Servo pulses stop 0.3 s after closing (`RELAX_SERVOS`). Alternative: `ANGLE_CLOSED = {5, 5}` |
| Possible over-voltage on the Blue Pill | Fresh 4xAA > 6 V regulator limit (662K) | Use slightly used batteries, or a series diode |

**Status:** the full mission (lander exit, deployment, heartbeat, survival entry, survival exit, cleaning, redeployment) worked in a mock box test on Nov 15, 2026.

---

## Tuning guide

All settings are in the SETTINGS block at the top of `rover_firmware.ino`.

| Symptom | Setting | Change |
|---|---|---|
| Rover doesn't clear the lander / goes too far | `DRIVE_OUT_MS` (3600) | raise / lower |
| Heartbeat moves the wrong distance | `MS_PER_CM` (40) | measure: if 15 cm comes out as 10 cm, use 40 x 15 / 10 = 60 |
| Rover drifts away over many heartbeats | `HEARTBEAT_CM` | keep the moves summing to 0; adjust forward vs back time |
| Survival doesn't trigger in the room storm | `STORM_LIGHT` (0.70) | raise to 0.80 (triggers on a 20% drop) |
| Shadows or people leaning over trigger survival | `STORM_LIGHT` or `TAU_CONFIRM_MS` | lower to 0.60, or hold longer than 2 s |
| Doesn't detect the lander as dark | `LANDER_DARK_RATIO` (0.70), `ABS_DARK` (150) | raise the ratio, seal light gaps |
| Door not detected | `DOOR_RATIO` (1.25), IR range screw | lower to 1.15; set the IR so it sees the closed door but not the sand |
| Ramp still opening when it drives | `DOOR_OPEN_WAIT_MS` (5000) | raise |
| Panels don't reach the vibration zone / hit too hard | `ANGLE_PARTIAL` (40) | adjust per servo |
| Panels not flat open / buzzing at the ends | `ANGLE_OPEN` (170), `ANGLE_CLOSED` (0), `SERVO_MIN_US` / `SERVO_MAX_US` | back off a few degrees from the stop |
| Panels pushed open by the fan while survival is limp | `RELAX_SERVOS` | set `false` and use `ANGLE_CLOSED = {5, 5}` |
| Cleaning not effective / too harsh on hinges | `SHAKE_PASSES` (3), `SHAKE_SPEEDUP` (1.3) | adjust |
| Rover drives the wrong way | `INVERT_FRONT`, `INVERT_BACK` | flip |

**Testing tips**

- First run of anything with wheels lifted (rover on a mug).
- Don't touch or shade the sensors for 1 s after the panels finish opening: that's when "normal light" (tau 0.5) is recorded.
- Upload over USB, unplug USB, then connect the battery.
