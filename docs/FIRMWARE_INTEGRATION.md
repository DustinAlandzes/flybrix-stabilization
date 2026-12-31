# Linking flybrix-core into the C++ firmware

Status: **designed, not built or flown.** The staticlib builds for `thumbv7em-none-eabi` and the header is exercised
on the host (`scripts/ffi-smoke.sh`). Nothing here has been linked with the Teensyduino toolchain. The firmware fork
was not modified.

## Why this target

The MK20DX256 is a Cortex-M4 without an FPU (stated by the mk20dx-hal README and STATUS.md). `thumbv7em-none-eabi` is
the soft-float ABI and matches Teensyduino's default flags. `thumbv7em-none-eabihf` would emit FPU instructions and
fault. `flybrix-core` is integer-only so soft-float cost is not a factor. Checked on the built archive: ELF attribute
`Tag_CPU_arch: v7E-M`, no `Tag_FP_arch`.

Built size (release, before the C++ link garbage-collects): the crate's own object is about 1.7 KB of code. It pulls
`__aeabi_uldivmod` and `__aeabi_memclr4` from the bundled `compiler_builtins`. `FbCore` is 48 bytes of RAM.

## Build the library and header

```sh
cargo mcu                      # alias for: cargo build -p flybrix-core --release --target thumbv7em-none-eabi
# -> target/thumbv7em-none-eabi/release/libflybrix_core.a
scripts/gen-header.sh          # -> include/flybrix_core.h  (needs cbindgen 0.29.2)
scripts/gen-header.sh --check  # fails when the committed header is stale
```

## Link it

Two build setups exist and they behave differently.

1. **PlatformIO** (the Flybrix/flybrix repo's `firmware/platformio.ini`, Teensyduino 1.62 core, `board_build.f_cpu = 96000000`).
   Recommended. Add:
   ```ini
   build_flags =
       -I<path to flybrix-stabilization>/include
       -L<path to flybrix-stabilization>/target/thumbv7em-none-eabi/release
       -lflybrix_core
       -Wl,--gc-sections
   extra_scripts = pre:build_rust.py     ; runs `cargo mcu` before the build
   ```
2. **Arduino IDE 1.8.5 + Teensyduino 1.41** (the fork's README). Arduino libraries can ship a prebuilt `.a` through
   `precompiled=true` in `library.properties`, but I could not confirm which IDE version first supports that and 1.8.5
   may not. Prefer PlatformIO.

Things that can go wrong at link time (all untested):
* Duplicate symbols between Rust's `compiler_builtins` and the toolchain's libgcc. Put `-lflybrix_core` after the
  Arduino objects so libgcc wins, or try `-Wl,--allow-multiple-definition` as a last resort.
* The archive is large because it carries all of `core`. `--gc-sections` removes what is unused.
* Rust `panic = "abort"` plus the spin-loop panic handler means a panic hangs the CPU. Enable the K20 watchdog in the
  shell (no firmware source in this fork references `WDOG` or a watchdog; Teensyduino's startup code was not checked) so a
  hang resets the board.

## Where it hooks in

In `flybrix-firmware` the setpoint path is `SET_SERIAL_RC` -> `SerialRc::update()` -> `RcMux::query()` (40 Hz task
`processPilotInput`) -> `PilotCommand::processCommands` -> `Control::calculateControlVectors` (320 Hz).
Put the guard between the first two. Sketch of the change in the firmware (not applied, not compiled):

```cpp
// systems.h : add   FbCore fb_core;      and in setup(): fb_core_init(&sys.fb_core, nullptr /* or custom limits */);

// serial_subcommands.h
DO_SUBCOMMAND(SET_SERIAL_RC) {
    uint8_t enabled; int16_t throttle, pitch, roll, yaw; uint8_t auxmask;
    if (!input.ParseInto(enabled, throttle, pitch, roll, yaw, auxmask)) return false;
    if (enabled) {
        FbSetpoint sp = {throttle, pitch, roll, yaw};
        fb_core_on_setpoint(&systems_.fb_core, micros(), &sp, (auxmask & 1) != 0);   // bit 0 = AUX1 LOW = arm request
    } else {
        fb_core_kill(&systems_.fb_core);
        serial_rc_.clear();
    }
    return true;
}

// flybrix-firmware.ino : new task at 40 Hz, listed before "pilot input"
bool runSetpointGuard() {
    FbSetpoint out;
    uint8_t mode = fb_core_step(&sys.fb_core, micros(), &out);
    // While disarmed the board still needs a fresh zero command with AUX1 not LOW so that it disables motors cleanly.
    sys.serialRc().update(mode == FB_MODE_DISARMED ? 0 : 1, out.throttle, out.pitch, out.roll, out.yaw);
    return true;
}
```

Open points for the real patch:
* Run the guard at the same 40 Hz as `processPilotInput` or faster. The core's timeout resolution is the call period.
* While `FB_MODE_ARMED` the guard passes AUX1 LOW (1). The firmware then performs its own ~1 s arming checks and holds
  controls at zero for 2 s. Throttle must stay 0 until telemetry shows `STATUS.ARMED`; otherwise the board stays in
  `ThrottleLocked` (see PROTOCOL.md). The ground station owns that wait.
* `now_us` is `micros()`; it wraps every 71.6 minutes and the core uses wrapping subtraction.
* `limits.max_tilt` is in stick counts. Convert from degrees using the board's real `command_to_value`, not the 30 deg default.

## C API summary

See `include/flybrix_core.h`. Ordering of calls:

```
fb_core_limits_default(&limits); (edit); fb_core_init(&core, &limits);    // once; returns 0 and falls back to defaults if invalid
fb_core_on_setpoint(&core, micros(), &sp, arm_request);                   // every received setpoint
mode = fb_core_step(&core, micros(), &out);                               // every control tick; out goes to the PID loop
fb_core_kill(&core);                                                      // kill switch
```

The generated header also exports the cross-repository constants `FB_COMMAND_SET_SERIAL_RC`,
`FB_SERIAL_RC_BODY_LEN`, `FB_STATE_SAFETY`, `FB_SAFETY_PROTOCOL_VERSION`, and `FB_CORE_ABI_VERSION`.
`scripts/check-firmware-contract.sh` verifies those values against the legacy firmware enums and regenerates the C
header and firmware COBS vectors in check-only mode.

When the firmware adds safety telemetry, state bit `FB_STATE_SAFETY` appends two bytes in this order:
`FB_SAFETY_PROTOCOL_VERSION`, then `fb_core_mode(&core)`. The field is emitted only when requested in the state mask,
so all existing masks and frames remain unchanged.

Behaviour (tests in `crates/flybrix-core/src/interlock.rs`):
* Boots disarmed. An arm request that is already high at boot is ignored until it has been seen low.
* Arms only when the arm request is on and throttle is in `0..=arm_throttle_max`.
* Output = clamp (throttle 0..`max_throttle`, tilt +-`max_tilt`, yaw +-`max_yaw`) then slew limit
  (throttle limited upward only; any decrease is immediate).
* Arm request low: disarm now, zero output.
* `fb_core_on_setpoint` records receipt time from the firmware's local `micros()` clock. No setpoint received for
  `timeout_us` triggers failsafe. Level out, throttle ramps down at `failsafe_descent_per_s`, then disarm.
  Latched: setpoints returning do not resume flight; the arm request must go low and high again.
