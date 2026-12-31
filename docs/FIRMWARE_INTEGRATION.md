# Linking flybrix-core into the C++ firmware

The `flybrix-firmware` branch `feat/rust-safety-integration` links the Rust safety core into the legacy Teensy 3.2 firmware. The integration builds and links without hardware; upload, USB/BLE operation, motor behavior, and flight remain hardware checks.

## Build integration

The firmware's `platformio.ini` selects `teensy31`, the Arduino framework, and a 96 MHz CPU. Its pre-build hook, `scripts/build_rust.py`, uses the stabilization workspace selected by `FLYBRIX_STABILIZATION_DIR`, runs the equivalent of `cargo mcu`, adds this repository's generated `include` directory, and appends `libflybrix_core.a` after the C++ objects in link order.

Use the project-local tool locations described in the root README, then run:

```sh
cd /projects/sandbox/flybrix-stabilization
cargo mcu
scripts/gen-header.sh --check
scripts/ffi-smoke.sh
scripts/gen-golden.sh --check /projects/sandbox/flybrix-firmware
scripts/check-firmware-contract.sh /projects/sandbox/flybrix-firmware

cd /projects/sandbox/flybrix-firmware
scripts/host-tests.sh /projects/sandbox/flybrix-stabilization
scripts/verify-build.sh /projects/sandbox/flybrix-stabilization
```

`verify-build.sh` performs a clean PlatformIO build, repeats the generated-header and cross-repository contract checks, inspects ARM attributes, reports ELF/map section sizes, and rejects undefined symbols. The verified image is Cortex-M4 Thumb-2 soft-float.
The review-fix build used 162,140 bytes of flash by section accounting and 48,864 bytes of RAM, compared with the
recorded legacy baseline of 159,956 flash and 48,692 RAM. PlatformIO reported 162,128 of 262,144 flash bytes and
48,864 of 65,536 RAM bytes. The small flash-accounting difference comes from the two reporting methods. Both remain
inside Teensy 3.2 limits.

The generated header exports `FB_COMMAND_SET_SERIAL_RC`, `FB_SERIAL_RC_BODY_LEN`, `FB_STATE_SAFETY`, `FB_SAFETY_PROTOCOL_VERSION`, and `FB_CORE_ABI_VERSION`. The firmware has compile-time command/state checks, and `SafetyBridge` verifies `fb_core_abi_version()` before accepting input.

## Runtime handoff

C++ continues to own drivers, sensors, AHRS, PID cascades, mixing, motor PWM, and BLE setup. Rust owns only setpoint interlocking through the generated C ABI.

A complete `SET_SERIAL_RC` body is passed to `SafetyBridge::accept` with the local `micros()` receipt time. The scheduler runs `processSafetyInput` at 40 Hz immediately before `processPilotInput`:

1. Before any complete serial setpoint arrives, the guard leaves `SerialRc` untouched, so the default cPPM receiver remains eligible in `RcMux`.
2. After the first complete serial setpoint activates serial ownership, the guard calls `fb_core_step` and refreshes `SerialRc` on every guard tick.
3. Armed/failsafe output carries AUX1 LOW. Disarmed output is zero with AUX clear, so a serial session retains ownership while safely disarmed.
4. `processPilotInput` then queries `RcMux`; the existing pilot, control, PID, mixing, and motor paths are unchanged.

`SafetyBridge` starts disarmed, requires arm-low before arm-high, clamps and slews setpoints, uses a wrapping local receipt-time watchdog, and latches failsafe. A disabled command or AUX-clear command disarms immediately. Throttle must remain zero until safety mode and firmware `STATUS.ARMED` both confirm arming.

State bit 27 is additive safety telemetry with two bytes: protocol version, then core mode. Existing masks retain their previous byte layout.

## C API order

```text
fb_core_limits_default(&limits)
fb_core_init(&core, &limits)                  // once
fb_core_on_setpoint(&core, micros(), &sp, arm_request)
fb_core_step(&core, micros(), &out)           // 40 Hz guard task
fb_core_kill(&core)                           // immediate local kill
```

The target is `thumbv7em-none-eabi`, which matches the MK20DX256 Cortex-M4 soft-float ABI. `FbCore` is 48 bytes. Generated archives, maps, ELF/HEX files, PlatformIO packages, and toolchains remain untracked.

## Remaining hardware boundary

Automated checks do not upload firmware or open USB/BLE transports. Hardware work still includes USB and BLE command/telemetry checks, measured packet timing and loss, props-off arming and motor-direction checks, tethered thrust, and flight testing. No BLE connection interval or achieved packet rate is asserted before those measurements.
