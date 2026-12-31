//! Setpoint scaling and status flags, from `receiver.cpp`, `control.cpp`, `stateFlag.h`.

/// Full-scale throttle count. Mapped to `thrust_gain` (4095) in `Control::calculateControlVectors`.
pub const THROTTLE_MAX: i16 = 4095;
/// Full-scale pitch/roll/yaw count (symmetric).
pub const ANGLE_MAX: i16 = 2047;
/// Default `command_to_value` of the pitch/roll master PIDs: degrees at full-scale stick.
/// Stored in the board's config (`PIDParameters`); read the real value from the board before relying on it.
pub const DEFAULT_TILT_DEG_AT_FULL_SCALE: f32 = 30.0;
/// Default yaw slave `command_to_value` in deg/s (yaw master is bypassed by default, so yaw is a rate command).
pub const DEFAULT_YAW_RATE_DPS_AT_FULL_SCALE: f32 = 240.0;

/// Convert degrees to a pitch/roll count for a given full-scale angle, clamped to +-[`ANGLE_MAX`].
pub fn tilt_deg_to_counts(deg: f32, full_scale_deg: f32) -> i16 {
    let c = deg / full_scale_deg * f32::from(ANGLE_MAX);
    if c >= f32::from(ANGLE_MAX) {
        ANGLE_MAX
    } else if c <= -f32::from(ANGLE_MAX) {
        -ANGLE_MAX
    } else {
        c as i16
    }
}

/// Inverse of [`tilt_deg_to_counts`].
pub fn tilt_counts_to_deg(counts: i16, full_scale_deg: f32) -> f32 {
    f32::from(counts) / f32::from(ANGLE_MAX) * full_scale_deg
}

/// Aux mask bits for `SET_SERIAL_RC`. The firmware arms when AUX1 is LOW (`aux1 == RcCommand::AUX::Low`).
pub mod aux {
    pub const AUX1_LOW: u8 = 1 << 0;
    pub const AUX1_MID: u8 = 1 << 1;
    pub const AUX1_HIGH: u8 = 1 << 2;
    pub const AUX2_LOW: u8 = 1 << 3;
    pub const AUX2_MID: u8 = 1 << 4;
    pub const AUX2_HIGH: u8 = 1 << 5;
}

/// `Status` bits in `stateFlag.h`, as carried by the STATUS state field.
pub mod status {
    pub const NO_SIGNAL: u16 = 1 << 3;
    pub const IDLE: u16 = 1 << 4;
    pub const ARMING: u16 = 1 << 5;
    pub const RECORDING_SD: u16 = 1 << 6;
    pub const LOOP_SLOW: u16 = 1 << 8;
    pub const ARMED: u16 = 1 << 10;
    pub const BATTERY_LOW: u16 = 1 << 11;
    pub const BATTERY_CRITICAL: u16 = 1 << 12;
    pub const LOG_FULL: u16 = 1 << 13;
    pub const CRASH_DETECTED: u16 = 1 << 14;
    pub const OVERRIDE: u16 = 1 << 15;
}
