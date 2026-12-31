//! Arming interlock, link watchdog and setpoint conditioning.
//!
//! Data flow on the Teensy:
//! ```text
//!  BLE/UART --(C++ COBS parser)--> fb_core_on_setpoint() ... fb_core_step() --> SerialRc::update()
//!                                                                              --> firmware PID cascade
//! ```
//! The firmware keeps its own arming sequence and 1 s hold-last-command timeout
//! (`PilotCommand::processCommands`, `RcTracker`, see docs/PROTOCOL.md). This layer sits in front of
//! that and is deliberately stricter and faster.

use crate::logic::{clamp_i16, max_delta, slew, slew_up_only};
use flybrix_proto::rc::{ANGLE_MAX, THROTTLE_MAX};

pub const FB_MODE_DISARMED: u8 = 0;
pub const FB_MODE_ARMED: u8 = 1;
pub const FB_MODE_FAILSAFE: u8 = 2;

/// Setpoint in the firmware's stick-count units (see `flybrix_proto::rc`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FbSetpoint {
    /// 0..=4095
    pub throttle: i16,
    /// -2047..=2047
    pub pitch: i16,
    /// -2047..=2047
    pub roll: i16,
    /// -2047..=2047
    pub yaw: i16,
}

impl From<flybrix_proto::msg::SerialRc> for FbSetpoint {
    fn from(rc: flybrix_proto::msg::SerialRc) -> Self {
        Self {
            throttle: rc.throttle,
            pitch: rc.pitch,
            roll: rc.roll,
            yaw: rc.yaw,
        }
    }
}

/// All limits are in stick counts or counts per second. The defaults are conservative
/// placeholders for the first tethered tests, not tuned values.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FbLimits {
    /// Upper clamp for throttle, <= 4095.
    pub max_throttle: u16,
    /// Clamp for |pitch| and |roll|, <= 2047. With the default 30 deg full scale, 683 is about 10 deg.
    pub max_tilt: u16,
    /// Clamp for |yaw|, <= 2047.
    pub max_yaw: u16,
    /// Max rate of change of pitch/roll, counts per second.
    pub tilt_slew_per_s: u16,
    /// Max rate of change of yaw, counts per second.
    pub yaw_slew_per_s: u16,
    /// Max rate of INCREASE of throttle, counts per second. Decreases are not limited.
    pub throttle_slew_up_per_s: u16,
    /// Throttle ramp-down rate during failsafe, counts per second.
    pub failsafe_descent_per_s: u16,
    /// Arming is refused unless throttle is in 0..=this value.
    pub arm_throttle_max: u16,
    /// A setpoint older than this triggers failsafe. Valid range 10 ms to 5 s.
    pub timeout_us: u32,
}

impl FbLimits {
    pub const fn conservative() -> Self {
        Self {
            max_throttle: 3072,
            max_tilt: 683,
            max_yaw: 683,
            tilt_slew_per_s: 2000,
            yaw_slew_per_s: 2000,
            throttle_slew_up_per_s: 2000,
            failsafe_descent_per_s: 1000,
            arm_throttle_max: 50,
            timeout_us: 200_000,
        }
    }

    pub fn is_valid(&self) -> bool {
        self.max_throttle <= THROTTLE_MAX as u16
            && self.max_tilt <= ANGLE_MAX as u16
            && self.max_yaw <= ANGLE_MAX as u16
            && self.tilt_slew_per_s > 0
            && self.yaw_slew_per_s > 0
            && self.throttle_slew_up_per_s > 0
            && self.failsafe_descent_per_s > 0
            && self.arm_throttle_max <= self.max_throttle
            && (10_000..=5_000_000).contains(&self.timeout_us)
    }
}

impl Default for FbLimits {
    fn default() -> Self {
        Self::conservative()
    }
}

/// State of one link. Plain data so the C++ shell can allocate it statically; always set it up with
/// `fb_core_init`. Fields are private to the logic: do not write to them from C++.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct FbCore {
    pub limits: FbLimits,
    pub mode: u8,
    /// 1 once the arm request was seen low since boot / last failsafe.
    pub rearm_ok: u8,
    /// 1 once any setpoint arrived.
    pub have_rx: u8,
    pub started: u8,
    pub last_rx_us: u32,
    pub last_step_us: u32,
    pub target: FbSetpoint,
    pub out: FbSetpoint,
}

impl FbCore {
    pub fn new(limits: FbLimits) -> Self {
        Self {
            limits,
            mode: FB_MODE_DISARMED,
            // Boot with the arm request already high must NOT arm: it has to be seen low first.
            rearm_ok: 0,
            have_rx: 0,
            started: 0,
            last_rx_us: 0,
            last_step_us: 0,
            target: FbSetpoint::default(),
            out: FbSetpoint::default(),
        }
    }

    /// Immediate disarm, zero output. Also what an arm request of 0 does.
    pub fn kill(&mut self) {
        self.mode = FB_MODE_DISARMED;
        self.out = FbSetpoint::default();
        self.target = FbSetpoint::default();
    }

    /// Record a freshly received setpoint. `arm_request` != 0 means "armed switch on".
    pub fn on_setpoint(&mut self, now_us: u32, sp: FbSetpoint, arm_request: bool) {
        self.last_rx_us = now_us;
        self.have_rx = 1;
        self.target = sp;

        if !arm_request {
            self.kill();
            self.rearm_ok = 1;
            return;
        }
        if self.mode == FB_MODE_DISARMED
            && self.rearm_ok == 1
            && (0..=self.limits.arm_throttle_max as i16).contains(&sp.throttle)
        {
            self.mode = FB_MODE_ARMED;
            self.out = FbSetpoint::default();
        }
    }

    /// Advance the state machine and compute the conditioned setpoint to hand to the PID loop.
    /// Call at a steady rate (the firmware's control task runs at 320 Hz) and at least as often as the
    /// link timeout. Returns the current mode.
    pub fn step(&mut self, now_us: u32, out: &mut FbSetpoint) -> u8 {
        let dt = if self.started == 1 {
            now_us.wrapping_sub(self.last_step_us)
        } else {
            0
        };
        self.started = 1;
        self.last_step_us = now_us;

        if self.mode == FB_MODE_ARMED {
            let stale =
                self.have_rx == 0 || now_us.wrapping_sub(self.last_rx_us) > self.limits.timeout_us;
            if stale {
                self.mode = FB_MODE_FAILSAFE;
            }
        }

        let l = self.limits;
        match self.mode {
            FB_MODE_ARMED => {
                let want = FbSetpoint {
                    throttle: clamp_i16(self.target.throttle, 0, l.max_throttle as i16),
                    pitch: clamp_i16(self.target.pitch, -(l.max_tilt as i16), l.max_tilt as i16),
                    roll: clamp_i16(self.target.roll, -(l.max_tilt as i16), l.max_tilt as i16),
                    yaw: clamp_i16(self.target.yaw, -(l.max_yaw as i16), l.max_yaw as i16),
                };
                let tilt = max_delta(l.tilt_slew_per_s, dt);
                self.out = FbSetpoint {
                    throttle: slew_up_only(
                        self.out.throttle,
                        want.throttle,
                        max_delta(l.throttle_slew_up_per_s, dt),
                    ),
                    pitch: slew(self.out.pitch, want.pitch, tilt),
                    roll: slew(self.out.roll, want.roll, tilt),
                    yaw: slew(self.out.yaw, want.yaw, max_delta(l.yaw_slew_per_s, dt)),
                };
            }
            FB_MODE_FAILSAFE => {
                // Level out, then bring throttle down at a fixed rate. Latched: only an arm request
                // seen low can re-arm, so a returning link never silently resumes flight.
                let tilt = max_delta(l.tilt_slew_per_s, dt);
                self.out = FbSetpoint {
                    throttle: slew(
                        self.out.throttle,
                        0,
                        max_delta(l.failsafe_descent_per_s, dt),
                    ),
                    pitch: slew(self.out.pitch, 0, tilt),
                    roll: slew(self.out.roll, 0, tilt),
                    yaw: slew(self.out.yaw, 0, max_delta(l.yaw_slew_per_s, dt)),
                };
                if self.out.throttle == 0 {
                    self.mode = FB_MODE_DISARMED;
                    self.rearm_ok = 0;
                    self.out = FbSetpoint::default();
                }
            }
            _ => {
                self.out = FbSetpoint::default();
            }
        }
        *out = self.out;
        self.mode
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u32 = 1_000;

    fn limits() -> FbLimits {
        FbLimits {
            max_throttle: 3000,
            max_tilt: 500,
            max_yaw: 400,
            tilt_slew_per_s: 1000,
            yaw_slew_per_s: 1000,
            throttle_slew_up_per_s: 1000,
            failsafe_descent_per_s: 1000,
            arm_throttle_max: 20,
            timeout_us: 100 * MS,
        }
    }

    fn sp(t: i16, p: i16, r: i16, y: i16) -> FbSetpoint {
        FbSetpoint {
            throttle: t,
            pitch: p,
            roll: r,
            yaw: y,
        }
    }

    /// Arm a fresh core: arm low, then high with low throttle.
    fn armed_core(now: &mut u32) -> FbCore {
        let mut c = FbCore::new(limits());
        c.on_setpoint(*now, sp(0, 0, 0, 0), false);
        *now += 20 * MS;
        c.on_setpoint(*now, sp(0, 0, 0, 0), true);
        let mut out = FbSetpoint::default();
        assert_eq!(c.step(*now, &mut out), FB_MODE_ARMED);
        c
    }

    /// Run `step` every 5 ms for `ms` milliseconds, re-sending the same setpoint every 20 ms when `feed`.
    fn run(c: &mut FbCore, now: &mut u32, ms: u32, feed: Option<FbSetpoint>) -> FbSetpoint {
        let mut out = FbSetpoint::default();
        let end = *now + ms * MS;
        let mut next_rx = *now;
        while *now < end {
            *now += 5 * MS;
            if let Some(s) = feed {
                if *now >= next_rx {
                    c.on_setpoint(*now, s, true);
                    next_rx = *now + 20 * MS;
                }
            }
            c.step(*now, &mut out);
        }
        out
    }

    #[test]
    fn limits_validation() {
        assert!(FbLimits::conservative().is_valid());
        let mut l = limits();
        l.max_throttle = 4096;
        assert!(!l.is_valid());
        l = limits();
        l.max_tilt = 2048;
        assert!(!l.is_valid());
        l = limits();
        l.timeout_us = 0;
        assert!(!l.is_valid());
        l = limits();
        l.timeout_us = 6_000_000;
        assert!(!l.is_valid());
        l = limits();
        l.tilt_slew_per_s = 0;
        assert!(!l.is_valid());
        l = limits();
        l.arm_throttle_max = l.max_throttle + 1;
        assert!(!l.is_valid());
    }

    #[test]
    fn boots_disarmed_and_outputs_zero() {
        let mut c = FbCore::new(limits());
        let mut out = sp(9, 9, 9, 9);
        assert_eq!(c.step(1000, &mut out), FB_MODE_DISARMED);
        assert_eq!(out, FbSetpoint::default());
    }

    #[test]
    fn arm_switch_already_high_at_boot_does_not_arm() {
        let mut c = FbCore::new(limits());
        let mut out = FbSetpoint::default();
        c.on_setpoint(0, sp(0, 0, 0, 0), true);
        assert_eq!(c.step(5 * MS, &mut out), FB_MODE_DISARMED);
        // Seen low, then high: arms.
        c.on_setpoint(10 * MS, sp(0, 0, 0, 0), false);
        c.on_setpoint(30 * MS, sp(0, 0, 0, 0), true);
        assert_eq!(c.step(35 * MS, &mut out), FB_MODE_ARMED);
    }

    #[test]
    fn refuses_to_arm_with_throttle_outside_safe_range() {
        let mut c = FbCore::new(limits());
        let mut out = FbSetpoint::default();
        c.on_setpoint(0, sp(0, 0, 0, 0), false);
        c.on_setpoint(20 * MS, sp(-1, 0, 0, 0), true);
        assert_eq!(c.step(25 * MS, &mut out), FB_MODE_DISARMED);
        c.on_setpoint(40 * MS, sp(21, 0, 0, 0), true);
        assert_eq!(c.step(45 * MS, &mut out), FB_MODE_DISARMED);
        c.on_setpoint(60 * MS, sp(20, 0, 0, 0), true);
        assert_eq!(c.step(65 * MS, &mut out), FB_MODE_ARMED);
    }

    #[test]
    fn clamps_tilt_yaw_and_throttle() {
        let mut now = 0;
        let mut c = armed_core(&mut now);
        let out = run(
            &mut c,
            &mut now,
            5000,
            Some(sp(i16::MAX, i16::MIN, i16::MAX, i16::MIN)),
        );
        assert_eq!(out, sp(3000, -500, 500, -400));
    }

    #[test]
    fn rejects_negative_throttle() {
        let mut now = 0;
        let mut c = armed_core(&mut now);
        let out = run(&mut c, &mut now, 200, Some(sp(-500, 0, 0, 0)));
        assert_eq!(out.throttle, 0);
    }

    #[test]
    fn slew_limits_step_changes() {
        let mut now = 0;
        let mut c = armed_core(&mut now);
        // 100 ms at 1000 counts/s allows at most ~100 counts (+1 count rounding per step).
        let out = run(&mut c, &mut now, 100, Some(sp(2000, 400, -400, 0)));
        assert!(
            out.throttle > 50 && out.throttle <= 125,
            "throttle {}",
            out.throttle
        );
        assert!(out.pitch > 50 && out.pitch <= 125, "pitch {}", out.pitch);
        assert!(out.roll < -50 && out.roll >= -125, "roll {}", out.roll);
    }

    #[test]
    fn throttle_decrease_is_immediate() {
        let mut now = 0;
        let mut c = armed_core(&mut now);
        run(&mut c, &mut now, 3000, Some(sp(2500, 0, 0, 0)));
        let out = run(&mut c, &mut now, 10, Some(sp(100, 0, 0, 0)));
        assert_eq!(out.throttle, 100);
    }

    #[test]
    fn link_loss_triggers_failsafe_ramp_then_latches_disarmed() {
        let mut now = 0;
        let mut c = armed_core(&mut now);
        let flying = run(&mut c, &mut now, 3000, Some(sp(2000, 300, -300, 100)));
        assert_eq!(flying, sp(2000, 300, -300, 100));

        // No more setpoints. The last one arrived up to 20 ms ago, so 70 ms later the age is <= 90 ms: still armed.
        let mut out = FbSetpoint::default();
        now += 70 * MS;
        assert_eq!(c.step(now, &mut out), FB_MODE_ARMED);
        // 40 ms later the age is >= 110 ms, past the 100 ms timeout: failsafe, and throttle starts falling.
        now += 40 * MS;
        assert_eq!(c.step(now, &mut out), FB_MODE_FAILSAFE);
        assert!(out.throttle < 2000);
        // Ramp reaches zero (2000 counts at 1000/s = ~2 s), mode drops to disarmed.
        run(&mut c, &mut now, 2500, None);
        assert_eq!(c.mode, FB_MODE_DISARMED);
        assert_eq!(c.out, FbSetpoint::default());

        // The link comes back with the arm switch still on: must NOT re-arm.
        let after = run(&mut c, &mut now, 500, Some(sp(0, 0, 0, 0)));
        assert_eq!(c.mode, FB_MODE_DISARMED);
        assert_eq!(after, FbSetpoint::default());
        // Arm switch low then high: arms again.
        c.on_setpoint(now, sp(0, 0, 0, 0), false);
        now += 20 * MS;
        c.on_setpoint(now, sp(0, 0, 0, 0), true);
        let mut out = FbSetpoint::default();
        assert_eq!(c.step(now, &mut out), FB_MODE_ARMED);
    }

    #[test]
    fn setpoints_returning_during_failsafe_do_not_resume_flight() {
        let mut now = 0;
        let mut c = armed_core(&mut now);
        run(&mut c, &mut now, 3000, Some(sp(2000, 0, 0, 0)));
        now += 150 * MS;
        let mut out = FbSetpoint::default();
        assert_eq!(c.step(now, &mut out), FB_MODE_FAILSAFE);
        let out = run(&mut c, &mut now, 100, Some(sp(2000, 0, 0, 0)));
        assert!(
            out.throttle < 2000,
            "failsafe must keep descending, got {}",
            out.throttle
        );
    }

    #[test]
    fn arm_request_low_kills_output_immediately() {
        let mut now = 0;
        let mut c = armed_core(&mut now);
        run(&mut c, &mut now, 3000, Some(sp(2500, 200, 0, 0)));
        c.on_setpoint(now, sp(2500, 200, 0, 0), false);
        let mut out = sp(1, 1, 1, 1);
        assert_eq!(c.step(now + 5 * MS, &mut out), FB_MODE_DISARMED);
        assert_eq!(out, FbSetpoint::default());
    }

    #[test]
    fn no_setpoint_ever_received_cannot_stay_armed() {
        let mut c = FbCore::new(limits());
        c.mode = FB_MODE_ARMED; // simulate corrupted RAM
        c.out.throttle = 800;
        let mut out = FbSetpoint::default();
        assert_eq!(c.step(1, &mut out), FB_MODE_FAILSAFE);
        assert_eq!(c.step(1 + 5 * MS, &mut out), FB_MODE_FAILSAFE);
        assert!(out.throttle < 800);
    }

    #[test]
    fn timestamp_wraparound_is_handled() {
        let mut c = FbCore::new(limits());
        let mut out = FbSetpoint::default();
        let mut now = u32::MAX - 30 * MS;
        c.on_setpoint(now, sp(0, 0, 0, 0), false);
        // Arm, then fly at throttle 1000 for 1 s while the clock wraps (every 5 ms step, setpoint every 20 ms).
        for i in 0..200u32 {
            now = now.wrapping_add(5 * MS);
            if i % 4 == 0 {
                c.on_setpoint(now, sp(if i == 0 { 0 } else { 1000 }, 0, 0, 0), true);
            }
            c.step(now, &mut out);
        }
        assert!(now < 2_000_000, "clock must have wrapped");
        assert_eq!(c.mode, FB_MODE_ARMED);
        assert!(out.throttle > 500);
        // Silence: 60 ms after the last setpoint is still fine, 120 ms is not.
        let last = c.last_rx_us;
        assert_eq!(c.step(last.wrapping_add(60 * MS), &mut out), FB_MODE_ARMED);
        assert_eq!(
            c.step(last.wrapping_add(120 * MS), &mut out),
            FB_MODE_FAILSAFE
        );
    }

    #[test]
    fn converts_from_proto_serial_rc() {
        let rc = flybrix_proto::msg::SerialRc {
            enabled: true,
            throttle: 1,
            pitch: 2,
            roll: 3,
            yaw: 4,
            aux_mask: 1,
        };
        assert_eq!(FbSetpoint::from(rc), sp(1, 2, 3, 4));
    }
}
