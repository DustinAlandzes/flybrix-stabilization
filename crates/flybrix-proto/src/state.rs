//! Decoder for `State` messages (type 0): `SerialComm::States` in `serial_substates.h`.
//!
//! The mask selects which fields are present; they follow in ascending bit order with no padding.

use crate::Error;

/// State field bit numbers.
pub mod bit {
    pub const MICROS: u8 = 0;
    pub const STATUS: u8 = 1;
    pub const V0: u8 = 2;
    pub const I0: u8 = 3;
    pub const I1: u8 = 4;
    pub const ACCEL: u8 = 5;
    pub const GYRO: u8 = 6;
    pub const MAG: u8 = 7;
    pub const TEMPERATURE: u8 = 8;
    pub const PRESSURE: u8 = 9;
    pub const RX_PPM: u8 = 10;
    pub const AUX_CHAN_MASK: u8 = 11;
    pub const COMMANDS: u8 = 12;
    pub const F_AND_T: u8 = 13;
    pub const PID_FZ_MASTER: u8 = 14;
    pub const PID_TX_MASTER: u8 = 15;
    pub const PID_TY_MASTER: u8 = 16;
    pub const PID_TZ_MASTER: u8 = 17;
    pub const PID_FZ_SLAVE: u8 = 18;
    pub const PID_TX_SLAVE: u8 = 19;
    pub const PID_TY_SLAVE: u8 = 20;
    pub const PID_TZ_SLAVE: u8 = 21;
    pub const MOTOR_OUT: u8 = 22;
    pub const KINE_ANGLE: u8 = 23;
    pub const KINE_RATE: u8 = 24;
    pub const KINE_ALTITUDE: u8 = 25;
    pub const LOOP_COUNT: u8 = 26;
    /// Additive stabilization extension: safety protocol version and `flybrix-core` mode.
    pub const SAFETY: u8 = 27;
    pub const END_OF_STATES: u8 = 28;
}

pub mod safety_mode {
    pub const DISARMED: u8 = 0;
    pub const ARMED: u8 = 1;
    pub const FAILSAFE: u8 = 2;
}

/// Wire size in bytes of each state field, indexed by bit number.
/// Sources: `serial_substates.h` plus the types in `imu.h`, `BMP280.h`, `PID.h`, `motors.h`, `kinematics.h`.
pub const FIELD_SIZES: [usize; bit::END_OF_STATES as usize] = [
    4,  // MICROS         u32
    2,  // STATUS         u16
    2,  // V0             u16 raw ADC
    2,  // I0             u16 raw ADC
    2,  // I1             u16 raw ADC
    12, // ACCEL          3 x f32
    12, // GYRO           3 x f32
    12, // MAG            3 x f32
    2,  // TEMPERATURE    u16
    4,  // PRESSURE       u32
    12, // RX_PPM         6 x u16
    1,  // AUX_CHAN_MASK  u8
    8,  // COMMANDS       4 x i16 (throttle, pitch, roll, yaw)
    16, // F_AND_T        4 x f32
    24, 24, 24, 24, 24, 24, 24, 24, // 8 PID blocks: u32 time + 5 x f32
    16, // MOTOR_OUT      8 x u16
    12, // KINE_ANGLE     pitch, roll, yaw (rad) f32
    12, // KINE_RATE      pitch, roll, yaw (rad/s) f32
    4,  // KINE_ALTITUDE  f32 (m)
    4,  // LOOP_COUNT     u32
    2,  // SAFETY         protocol_version u8, core_mode u8
];

/// Mask covering every defined state field.
pub const ALL_FIELDS: u32 = (1u32 << bit::END_OF_STATES) - 1;

/// Expected body length for `mask`. Bits the firmware does not define are ignored.
pub fn body_len(mask: u32) -> usize {
    let mut total = 0;
    for (i, size) in FIELD_SIZES.iter().enumerate() {
        if mask & (1u32 << i) != 0 {
            total += size;
        }
    }
    total
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Rotation {
    pub pitch: f32,
    pub roll: f32,
    pub yaw: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RcCommand {
    pub throttle: i16,
    pub pitch: i16,
    pub roll: i16,
    pub yaw: i16,
}

/// Additive safety telemetry carried by state bit 27.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SafetyState {
    pub protocol_version: u8,
    pub core_mode: u8,
}

/// The subset of state fields this project uses. Fields that were not in the mask are `None`.
/// Everything else in the message is skipped by size.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct State {
    pub mask: u32,
    pub timestamp_us: Option<u32>,
    pub status: Option<u16>,
    /// Raw battery ADC reading. Conversion to volts is in `power.cpp` and not ported yet.
    pub v0_raw: Option<u16>,
    pub accel: Option<[f32; 3]>,
    pub gyro: Option<[f32; 3]>,
    /// Command the PID loop is currently using (after the firmware's own arming/timeout logic).
    pub command: Option<RcCommand>,
    pub motor_out: Option<[u16; 8]>,
    /// Radians.
    pub angle: Option<Rotation>,
    /// Radians per second.
    pub rate: Option<Rotation>,
    /// Barometric altitude change, metres.
    pub altitude: Option<f32>,
    pub loop_count: Option<u32>,
    pub safety: Option<SafetyState>,
}

struct Cursor<'a> {
    b: &'a [u8],
    at: usize,
}

impl Cursor<'_> {
    fn take<const N: usize>(&mut self) -> [u8; N] {
        let mut a = [0u8; N];
        a.copy_from_slice(&self.b[self.at..self.at + N]);
        self.at += N;
        a
    }
    fn skip(&mut self, n: usize) {
        self.at += n;
    }
    fn u16(&mut self) -> u16 {
        u16::from_le_bytes(self.take())
    }
    fn i16(&mut self) -> i16 {
        i16::from_le_bytes(self.take())
    }
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take())
    }
    fn f32(&mut self) -> f32 {
        f32::from_le_bytes(self.take())
    }
    fn v3(&mut self) -> [f32; 3] {
        [self.f32(), self.f32(), self.f32()]
    }
    fn rot(&mut self) -> Rotation {
        Rotation {
            pitch: self.f32(),
            roll: self.f32(),
            yaw: self.f32(),
        }
    }
}

/// Decode the body of a `State` message. `body` must be exactly [`body_len`]`(mask)` bytes.
pub fn decode_state(mask: u32, body: &[u8]) -> Result<State, Error> {
    let mask = mask & ALL_FIELDS;
    let want = body_len(mask);
    if body.len() < want {
        return Err(Error::ShortPayload);
    }
    if body.len() > want {
        return Err(Error::BadLength);
    }
    let mut c = Cursor { b: body, at: 0 };
    let mut s = State {
        mask,
        ..State::default()
    };
    for i in 0..bit::END_OF_STATES {
        if mask & (1u32 << i) == 0 {
            continue;
        }
        match i {
            bit::MICROS => s.timestamp_us = Some(c.u32()),
            bit::STATUS => s.status = Some(c.u16()),
            bit::V0 => s.v0_raw = Some(c.u16()),
            bit::ACCEL => s.accel = Some(c.v3()),
            bit::GYRO => s.gyro = Some(c.v3()),
            bit::COMMANDS => {
                s.command = Some(RcCommand {
                    throttle: c.i16(),
                    pitch: c.i16(),
                    roll: c.i16(),
                    yaw: c.i16(),
                })
            }
            bit::MOTOR_OUT => {
                let mut m = [0u16; 8];
                for v in m.iter_mut() {
                    *v = c.u16();
                }
                s.motor_out = Some(m);
            }
            bit::KINE_ANGLE => s.angle = Some(c.rot()),
            bit::KINE_RATE => s.rate = Some(c.rot()),
            bit::KINE_ALTITUDE => s.altitude = Some(c.f32()),
            bit::LOOP_COUNT => s.loop_count = Some(c.u32()),
            bit::SAFETY => {
                s.safety = Some(SafetyState {
                    protocol_version: c.take::<1>()[0],
                    core_mode: c.take::<1>()[0],
                })
            }
            other => c.skip(FIELD_SIZES[other as usize]),
        }
    }
    debug_assert_eq!(c.at, body.len());
    Ok(s)
}
