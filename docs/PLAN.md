# Project plan: Flybrix position hold with an off-board controller

Goal: a Flybrix quad that holds position indoors, controlled from a laptop over BLE, and later by a learned policy.

Architecture (two layers):

```
camera + pose estimator  ->  outer loop (laptop, 20-40 Hz)  --BLE-->  Teensy 3.2
                                setpoints: roll, pitch, yaw rate, throttle    |
                                                                        flybrix-core guard (arming, timeout, clamps, slew)
                                                                              |
                                                                        existing PID attitude loop (320 Hz, unchanged)
```

Motor commands never cross the radio. The laptop only sends setpoints, using the board's existing `SET_SERIAL_RC`
command (see `PROTOCOL.md`). Nothing goes over the internet.

Numbers below marked "proposed" are starting points to confirm by measurement, not facts.

## Phase 0: Link bring-up, props off

Why first: every later phase depends on what the BLE path really delivers, and the source shows tighter limits
than the original plan assumed (about 600 B/s from the board, one command consumed per 25 ms).

Work:
* Ground-station script that opens the board's BLE UART, sends `SET_SERIAL_RC` at 20, 30 and 40 Hz, requests a small
  state mask, and logs timestamps. Use `flybrix-proto` (Rust) or a thin Python port checked against `golden_vectors.txt`.
* Read the board's config (`REQ_EEPROM_DATA`) and record the real `command_to_value` scalings and PID bypass flags.
* Flash a build with the `flybrix-core` guard (see `FIRMWARE_INTEGRATION.md`), or stay on stock firmware for the
  first measurements.

Exit criteria (proposed):
* Command delivery: at least 95 % of frames at 30 Hz acknowledged (`REQ_RESPONSE` on 1 in 10 frames) over 5 minutes at 2 m.
* Latency: measured command-to-effect delay distribution recorded (p50, p95) using a gyro or motor-output change in the state stream. No design number is assumed until this exists.
* Telemetry: chosen state mask arrives at 15 Hz or better with under 5 % loss; STATUS and battery raw value decoded.
* Failure injection: unplugging the laptop dongle stops the motors per the guard's timeout (props off, motor output observed).

## Phase 1: Airframe and hardware fixes

Do before any control work, because learning cannot fix noise, flex or missing sensors.

* Build Juggernaut (low battery, dual frame, sandwich motor mounts) or Angle Armed. Remove pilot figure and windshield for tests.
* Matching props, flat launch surface, check trim, check vibration on the IMU (log gyro at rest and at 30 % throttle on a stand).
* Bench-test on a stand or tether with props off, then with props on and the airframe restrained.
* Record the baseline: attitude-hold step response (roll 5 degrees step) from the board's SD log.

Exit criteria (proposed):
* Gyro noise at hover throttle recorded and below a level you choose (write the number down here after measuring).
* No visible frame flex; props balanced; motors match within 5 % in static thrust or a note on the spread.
* Restrained attitude hold: roll/pitch settle within 1 s with no sustained oscillation.
* A 10 s tethered hover at low height without a flip.

## Phase 2: External pose estimator

* Camera at fixed mount, AprilTag on the quad, OpenCV `solvePnP` to get x, y, z, yaw. (Or iPhone Vision/LiDAR.) The ground-station pose tracker lives in `ground-station/` and is not implemented yet.
* Time-stamp every pose on the laptop clock. Keep the board's `MICROS` and the laptop clock related by a regression, so logs can be merged.
* Plot position and yaw with the quad stationary, then hand-carried.

Exit criteria (proposed):
* Stationary jitter: x/y standard deviation under 5 mm, z under 10 mm, yaw under 1 degree at 60 fps.
* Dropout: under 1 % of frames lost during a hand-carried path in the flight volume.
* End-to-end pose age (capture to usable) measured and under 50 ms.

## Phase 3: Classical hover baseline and dataset

* Cascaded PD/PID: position error -> velocity setpoint -> roll/pitch/throttle setpoints at 20-40 Hz.
* Throttle: board holds no altitude (no usable altitude sensor besides a coarse barometer), so z comes from the camera and a feed-forward hover throttle that depends on battery voltage.
* Start with z only on a tether, then x/y.
* Log schema (CSV or Parquet, one row per outer-loop tick): `t_host`, `pose{x,y,z,yaw,valid}`, `pose_age`, `setpoint{throttle,pitch,roll,yaw}`, `sent_setpoint` (after guard clamps if known from telemetry `COMMANDS`), `status`, `v0_raw`, `kine_angle`, `kine_rate`, `board_micros`, `link_ack`. High-rate IMU, motor and current logs come from the SD card (`SET_CARD_RECORDING`) and are merged by `MICROS`.

Exit criteria (proposed):
* 30 s hover inside a 20 cm cube, five runs in a row, on fresh batteries.
* Recovery from a 10 cm push in under 3 s.
* At least 30 minutes of logged flight with the schema above, validated by replaying one log through the pose-to-setpoint controller offline and reproducing the setpoints within rounding.

## Phase 4: System identification and learned policy

* Fit a residual dynamics model on the Phase 3 logs, including battery sag and the measured BLE delay (from Phase 0, not an assumed 25-40 ms).
* Train a compact PPO/TD3 or differentiable-simulation policy for the outer loop in PyTorch or JAX. Observations: pose, velocity, attitude, recent setpoints, battery. Actions: the same four setpoints.
* Keep the guard in the loop: the policy output goes through `flybrix-core` clamps and slew limits like any other source.

Exit criteria (proposed):
* Simulation model one-step prediction error under a threshold you pick from the logs (write it down when fitted).
* Sim-to-sim check: policy holds hover in a randomised version of the fitted model (mass, thrust, delay, noise).
* On hardware: tethered first, then free hover for 30 s at least as tight as the PID baseline in Phase 3, over five runs.
* A kill command from the laptop stops the motors within the Phase 0 measured latency.

## Phase 5 (optional): Network on the microcontroller

* The Teensy has no FPU and the board's control loop is already close to its time budget (the firmware's target average loop is 1.4 ms, with state estimation taking about 2 ms across two calls). A forward pass added to this loop can break the 320 Hz control task.
* Plan: quantised int8/int16 residual network in `flybrix-core`, executed in the 40 Hz task, with a measured worst-case cycle count before enabling.

Exit criteria (proposed):
* Worst-case forward-pass time measured on the board with the cycle counter, and the main loop's average delay still under the firmware's 1860 us warning threshold.
* Bit-exact match between the fixed-point network on the board and the host reference over 1000 recorded inputs.

## Safety rules

1. Props off for every bench test of link, arming or guard behaviour. Props go on only after Phase 0 passes.
2. First flights on a tether or in a net, over a soft floor, in a space with no people near the quad.
3. A person holds a kill action at all times: (a) a laptop key that sends `SET_SERIAL_RC` with AUX1 LOW cleared (stops the board in one frame), and (b) a physical battery disconnect within reach. The kill key must work from the main thread even if the controller hangs.
4. Failsafe timeout: the guard disarms after a short silence (default 200 ms in `FbLimits::conservative`, proposed). The board's own behaviour is 1 s hold then zero throttle, so do not rely on it.
5. Geofence on the laptop: if the pose is invalid for more than N frames, or outside the allowed box, send the kill.
6. Limit tilt (default about 10 degrees) and throttle in the guard for the first flights; widen only with a recorded reason.
7. Never send motor override commands in flight. Do not change PID gains or config in flight.
8. Low battery: stop and land when `STATUS.BATTERY_LOW` is set. Do not fly a pack that the board flags.
9. One change at a time; every flight has a log.

## Risks

* BLE rate and latency may be worse than planned. The source shows about 600 B/s board-to-host and one command consumed per 25 ms; the BLE connection interval is set by the BMD module and the central. Mitigation: Phase 0 measurement; log to SD.
* Corrupt frames poison the next frame in the firmware reader. Mitigation: `encode_frame_resync`.
* The firmware's timeout is 1 s and then cuts throttle abruptly. Mitigation: the guard, plus Phase 0 failure injection.
* USB cannot carry commands in this firmware, so a USB tether does not help with command-path tests without a firmware patch.
* No altitude sensor besides the barometer; z and x/y depend on the camera. Occlusion or a bad pose is the main flight risk. Mitigation: geofence and pose validity checks.
* Magnetometer yaw drifts indoors; the camera yaw must be the reference.
* 1S battery sag changes thrust during a flight; the policy and the baseline both need voltage in the loop.
* Teensy 3.2 is discontinued (PJRC, final batch October 2023). Spares are used boards only.
* CPU budget on the Teensy is tight (Phase 5).
* Rust link into the Arduino/Teensyduino build is untested (`FIRMWARE_INTEGRATION.md`).
* The youngest part of the stack is `mk20dx-hal`, relevant only if a full bare-metal rewrite is attempted later.

## Assumptions I could not verify

From the original plan, unless stated otherwise.

| Statement | Status |
|---|---|
| 20-byte `MSG_SETPOINT`/`MSG_TELEMETRY`, CRC-16/CCITT-FALSE, `ext_proto` | **Wrong for this firmware.** Real: COBS + XOR checksum, variable-length messages. |
| Firmware version 1.6.1 | `version.h` in the fork says 1.6.0 and its README says 1.5.1 ships. Config verification requires an exact version match. |
| Teensy 3.2 is Cortex-M4 without FPU, 64 KB SRAM, 256 KB flash | Consistent with the mk20dx-hal README. Not checked against the NXP datasheet. |
| 96 MHz overclock | Verified in sources: fork README ("96 MHz (overclock)") and `board_build.f_cpu = 96000000` in Flybrix/flybrix. |
| Teensy 3.2 discontinued October 2023 | Verified on the PJRC product page. |
| Flybrix/flybrix modernization repo | Exists (github.com/Flybrix/flybrix). Contains a PlatformIO firmware snapshot with Teensyduino 1.62, TypeScript protocol/core packages, and a Tauri + React app (USB serial working, BLE via btleplug planned). Its protocol source files are identical to the fork's. It has no Rust protocol crate and no `ext_proto`. |
| mk20dx-hal covers uart/i2c/spi/pwm/adc/dac/dma/flash/usb | Repo cosmikwolf/mk20dx-hal, crate version 0.3.2, last push 2026-11-05, about 300 downloads. README lists those peripherals. STATUS.md reports 247 on-target tests on a Teensy 3.2 (self-reported). Its docs list 72 MHz as max clock in one table and 72/96/120 MHz presets elsewhere. Not tried by me. |
| iOS/macOS CoreBluetooth minimum connection interval 15 ms | Not verified (Apple's guideline PDF could not be parsed here). The module and central decide the interval. |
| 20-30 Hz reliable over BLE | Not measured. Source suggests host-to-board 20-40 Hz is workable and board-to-host is limited to about 14-20 Hz for small state frames. |
| Int8 MLP forward pass under 1 ms on the Teensy | Not measured. Unclear whether it fits in the loop budget. |
| AprilTag/OpenCV pose tracker under 1 ms on an M1; 60 fps | Not measured. |
| 25-40 ms BLE delay | Not measured. The 40 Hz command task alone adds up to 25 ms. |
| Rust staticlib links into the Teensyduino build | Not tried. The library builds, the header compiles as C++, and a host link test passes. |
| BMD module model, its BLE parameters | Not in this repo. Firmware comments say "Rigado BMDWare" and use `at$` AT commands. |
