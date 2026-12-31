//! flybrix-core: safety layer for an external (off-board) setpoint source.
//!
//! * Integer only. The Teensy 3.2 (MK20DX256, Cortex-M4) has no FPU, so floats would be emulated in software.
//! * `no_std` when built for a bare-metal target (`target_os = "none"`, e.g. `thumbv7em-none-eabi`).
//!   On a host target the crate links `std` so that `cargo build` and `cargo test` work natively.
//! * Exposes a small `extern "C"` API. The header is generated into `include/flybrix_core.h` with
//!   `scripts/gen-header.sh` (cbindgen).

#![cfg_attr(target_os = "none", no_std)]

pub mod interlock;
pub mod logic;

pub use interlock::{
    FbCore, FbLimits, FbSetpoint, FB_MODE_ARMED, FB_MODE_DISARMED, FB_MODE_FAILSAFE,
};

/// Bump when a `#[repr(C)]` struct layout or function signature changes.
pub const FB_CORE_ABI_VERSION: u32 = 1;
/// Firmware command bit for the unchanged `SET_SERIAL_RC` body.
pub const FB_COMMAND_SET_SERIAL_RC: u8 = 18;
/// Wire length of the unchanged `SET_SERIAL_RC` body.
pub const FB_SERIAL_RC_BODY_LEN: u8 = 10;
/// Additive state bit carrying safety protocol version and core mode.
pub const FB_STATE_SAFETY: u8 = 27;
/// Version byte carried first in the safety state field.
pub const FB_SAFETY_PROTOCOL_VERSION: u8 = 1;

/// A panic on the MCU parks the core. The C++ shell should run the K20 watchdog (WDOG) so that a hang resets
/// the board and the radio-link failsafe takes over; see docs/FIRMWARE_INTEGRATION.md.
#[cfg(all(target_os = "none", not(test)))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {
        core::hint::spin_loop();
    }
}

/// Version of the C ABI described by `flybrix_core.h`. Compare against `FB_CORE_ABI_VERSION` in the header.
#[no_mangle]
pub extern "C" fn fb_core_abi_version() -> u32 {
    FB_CORE_ABI_VERSION
}

/// Write the conservative default limits to `out`. Null is ignored.
///
/// # Safety
/// `out` must be null or point to writable memory for one `FbLimits`.
#[no_mangle]
pub unsafe extern "C" fn fb_core_limits_default(out: *mut FbLimits) {
    if let Some(out) = out.as_mut() {
        *out = FbLimits::conservative();
    }
}

/// Returns 1 when `limits` is internally consistent, otherwise 0. Null returns 0.
///
/// # Safety
/// `limits` must be null or point to a readable `FbLimits`.
#[no_mangle]
pub unsafe extern "C" fn fb_core_limits_valid(limits: *const FbLimits) -> u8 {
    limits.as_ref().is_some_and(FbLimits::is_valid) as u8
}

/// Initialise `core` (disarmed, no setpoint seen). Returns 1 on success. If `limits` is null or
/// invalid, `core` is initialised with the conservative defaults and 0 is returned.
///
/// # Safety
/// `core` must be null or point to writable memory for one `FbCore`; `limits` must be null or readable.
#[no_mangle]
pub unsafe extern "C" fn fb_core_init(core: *mut FbCore, limits: *const FbLimits) -> u8 {
    let Some(core) = core.as_mut() else { return 0 };
    match limits.as_ref() {
        Some(l) if l.is_valid() => {
            *core = FbCore::new(*l);
            1
        }
        _ => {
            *core = FbCore::new(FbLimits::conservative());
            0
        }
    }
}

/// Feed a received setpoint. `now_us` is a free-running microsecond clock (the firmware's `micros()`).
/// `arm_request` non-zero means the arm switch is on; zero disarms immediately.
///
/// # Safety
/// `core` must have been initialised by `fb_core_init`; `sp` must be readable. Null pointers are ignored.
#[no_mangle]
pub unsafe extern "C" fn fb_core_on_setpoint(
    core: *mut FbCore,
    now_us: u32,
    sp: *const FbSetpoint,
    arm_request: u8,
) {
    if let (Some(core), Some(sp)) = (core.as_mut(), sp.as_ref()) {
        core.on_setpoint(now_us, *sp, arm_request != 0);
    }
}

/// Advance the state machine and write the conditioned setpoint to `out`. Returns the mode
/// (`FB_MODE_*`). With null arguments it returns `FB_MODE_DISARMED` and writes nothing.
///
/// # Safety
/// `core` must have been initialised by `fb_core_init`; `out` must be writable.
#[no_mangle]
pub unsafe extern "C" fn fb_core_step(core: *mut FbCore, now_us: u32, out: *mut FbSetpoint) -> u8 {
    match (core.as_mut(), out.as_mut()) {
        (Some(core), Some(out)) => core.step(now_us, out),
        _ => FB_MODE_DISARMED,
    }
}

/// Current mode without advancing time.
///
/// # Safety
/// `core` must be null or initialised.
#[no_mangle]
pub unsafe extern "C" fn fb_core_mode(core: *const FbCore) -> u8 {
    core.as_ref().map_or(FB_MODE_DISARMED, |c| c.mode)
}

/// Kill switch: disarm now and zero the output.
///
/// # Safety
/// `core` must be null or initialised.
#[no_mangle]
pub unsafe extern "C" fn fb_core_kill(core: *mut FbCore) {
    if let Some(core) = core.as_mut() {
        core.kill();
    }
}

#[cfg(test)]
mod ffi_tests {
    use super::*;
    use core::mem::MaybeUninit;

    #[test]
    fn c_api_round_trip() {
        unsafe {
            let mut limits = MaybeUninit::<FbLimits>::uninit();
            fb_core_limits_default(limits.as_mut_ptr());
            let limits = limits.assume_init();
            assert_eq!(fb_core_limits_valid(&limits), 1);

            let mut core = MaybeUninit::<FbCore>::uninit();
            assert_eq!(fb_core_init(core.as_mut_ptr(), &limits), 1);
            let mut core = core.assume_init();

            let sp = FbSetpoint {
                throttle: 0,
                pitch: 0,
                roll: 0,
                yaw: 0,
            };
            fb_core_on_setpoint(&mut core, 0, &sp, 0);
            fb_core_on_setpoint(&mut core, 20_000, &sp, 1);
            let mut out = FbSetpoint {
                throttle: 5,
                pitch: 5,
                roll: 5,
                yaw: 5,
            };
            assert_eq!(fb_core_step(&mut core, 25_000, &mut out), FB_MODE_ARMED);
            assert_eq!(fb_core_mode(&core), FB_MODE_ARMED);
            assert_eq!(out, FbSetpoint::default());

            fb_core_kill(&mut core);
            assert_eq!(fb_core_mode(&core), FB_MODE_DISARMED);
        }
    }

    #[test]
    fn null_pointers_and_bad_limits_are_safe() {
        unsafe {
            assert_eq!(fb_core_limits_valid(core::ptr::null()), 0);
            assert_eq!(fb_core_init(core::ptr::null_mut(), core::ptr::null()), 0);
            assert_eq!(
                fb_core_step(core::ptr::null_mut(), 0, core::ptr::null_mut()),
                FB_MODE_DISARMED
            );
            fb_core_kill(core::ptr::null_mut());
            fb_core_on_setpoint(core::ptr::null_mut(), 0, core::ptr::null(), 1);

            let mut bad = FbLimits::conservative();
            bad.max_throttle = 9999;
            let mut core = MaybeUninit::<FbCore>::uninit();
            assert_eq!(fb_core_init(core.as_mut_ptr(), &bad), 0);
            // Falls back to safe defaults rather than leaving the struct uninitialised.
            assert_eq!(core.assume_init().limits, FbLimits::conservative());
        }
    }

    #[test]
    fn c_layout_is_stable() {
        // tools/ffi-smoke/smoke.cpp static_asserts the same numbers against the generated header.
        // If you change a struct, update both and bump FB_CORE_ABI_VERSION.
        assert_eq!(core::mem::size_of::<FbSetpoint>(), 8);
        assert_eq!(core::mem::size_of::<FbLimits>(), 20);
        assert_eq!(core::mem::size_of::<FbCore>(), 48);
        assert_eq!(core::mem::align_of::<FbCore>(), 4);
    }

    #[test]
    fn abi_version_is_exposed() {
        assert_eq!(fb_core_abi_version(), FB_CORE_ABI_VERSION);
        assert_eq!(
            FB_COMMAND_SET_SERIAL_RC,
            flybrix_proto::msg::cmd::SET_SERIAL_RC
        );
        assert_eq!(
            usize::from(FB_SERIAL_RC_BODY_LEN),
            flybrix_proto::msg::SerialRc::WIRE_LEN
        );
        assert_eq!(FB_STATE_SAFETY, flybrix_proto::state::bit::SAFETY);
        assert_eq!(
            FB_MODE_DISARMED,
            flybrix_proto::state::safety_mode::DISARMED
        );
        assert_eq!(FB_MODE_ARMED, flybrix_proto::state::safety_mode::ARMED);
        assert_eq!(
            FB_MODE_FAILSAFE,
            flybrix_proto::state::safety_mode::FAILSAFE
        );
        assert_eq!(
            FB_SAFETY_PROTOCOL_VERSION,
            flybrix_proto::SAFETY_PROTOCOL_VERSION
        );
    }
}
