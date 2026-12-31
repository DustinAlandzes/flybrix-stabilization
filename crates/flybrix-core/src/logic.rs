//! Pure integer helpers. No state, no I/O, no floats (the Teensy 3.2 has no FPU).

/// Longest time step the slew limiter will credit. If the caller stalls for longer than this,
/// the output still moves by at most this much "time" worth of slew.
pub(crate) const MAX_DT_US: u32 = 100_000;

pub fn clamp_i16(v: i16, lo: i16, hi: i16) -> i16 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

/// Largest change allowed in `dt_us` at `rate_per_s` counts per second, rounded up so a non-zero
/// rate always makes progress when `dt_us > 0`.
pub fn max_delta(rate_per_s: u16, dt_us: u32) -> i16 {
    let dt = dt_us.min(MAX_DT_US);
    let d = (u64::from(rate_per_s) * u64::from(dt)).div_ceil(1_000_000);
    d.min(i16::MAX as u64) as i16
}

/// Move `cur` toward `target` by at most `delta` counts.
pub fn slew(cur: i16, target: i16, delta: i16) -> i16 {
    let (c, t, d) = (i32::from(cur), i32::from(target), i32::from(delta));
    let next = if t > c {
        (c + d).min(t)
    } else {
        (c - d).max(t)
    };
    next as i16
}

/// Like [`slew`] but a decrease is applied immediately: only increases are rate limited.
pub fn slew_up_only(cur: i16, target: i16, delta: i16) -> i16 {
    if target <= cur {
        target
    } else {
        slew(cur, target, delta)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clamp_bounds() {
        assert_eq!(clamp_i16(5000, -10, 10), 10);
        assert_eq!(clamp_i16(-5000, -10, 10), -10);
        assert_eq!(clamp_i16(3, -10, 10), 3);
        assert_eq!(clamp_i16(i16::MIN, -2047, 2047), -2047);
    }

    #[test]
    fn max_delta_rounds_up_and_caps_dt() {
        assert_eq!(max_delta(1000, 0), 0);
        assert_eq!(max_delta(1000, 1), 1); // 0.001 count rounds up to 1
        assert_eq!(max_delta(1000, 20_000), 20);
        // 10 s stall is credited as MAX_DT_US only
        assert_eq!(max_delta(1000, 10_000_000), 100);
        assert_eq!(max_delta(u16::MAX, MAX_DT_US), 6554);
    }

    #[test]
    fn slew_moves_toward_target_without_overshoot() {
        assert_eq!(slew(0, 100, 30), 30);
        assert_eq!(slew(90, 100, 30), 100);
        assert_eq!(slew(0, -100, 30), -30);
        assert_eq!(slew(-90, -100, 30), -100);
        assert_eq!(slew(7, 7, 30), 7);
        assert_eq!(slew(i16::MAX - 1, i16::MAX, i16::MAX), i16::MAX);
        assert_eq!(slew(i16::MIN + 1, i16::MIN, i16::MAX), i16::MIN);
    }

    #[test]
    fn slew_up_only_drops_instantly() {
        assert_eq!(slew_up_only(3000, 0, 10), 0);
        assert_eq!(slew_up_only(0, 3000, 10), 10);
    }
}
