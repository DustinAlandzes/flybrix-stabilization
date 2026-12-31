//! Message header, command bits, and a builder for command payloads.
//!
//! Layout (little-endian): `type:u8, mask:u32, fields...`. For `Command` messages bit `i` of the
//! mask selects subcommand `i`, and the fields of the selected subcommands follow in ascending bit
//! order (firmware: `SerialComm::ProcessData`, `doSubcommands`).

use crate::Error;

/// `SerialComm::MessageType` in `serial.h`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum MessageType {
    State = 0,
    Command = 1,
    Timelog = 2,
    DebugString = 3,
    HistoryData = 4,
    AutopilotWait = 254,
    Response = 255,
}

impl MessageType {
    pub fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            0 => Self::State,
            1 => Self::Command,
            2 => Self::Timelog,
            3 => Self::DebugString,
            4 => Self::HistoryData,
            254 => Self::AutopilotWait,
            255 => Self::Response,
            _ => return None,
        })
    }
}

/// Command bit numbers: `SerialComm::Commands` in `serial_subcommands.h` (firmware 1.6.0).
pub mod cmd {
    pub const REQ_RESPONSE: u8 = 0;
    pub const SET_EEPROM_DATA: u8 = 1;
    pub const REINIT_EEPROM_DATA: u8 = 2;
    pub const REQ_EEPROM_DATA: u8 = 3;
    pub const REQ_ENABLE_ITERATION: u8 = 4;
    pub const MOTOR_OVERRIDE_SPEED_0: u8 = 5;
    pub const MOTOR_OVERRIDE_SPEED_1: u8 = 6;
    pub const MOTOR_OVERRIDE_SPEED_2: u8 = 7;
    pub const MOTOR_OVERRIDE_SPEED_3: u8 = 8;
    pub const MOTOR_OVERRIDE_SPEED_4: u8 = 9;
    pub const MOTOR_OVERRIDE_SPEED_5: u8 = 10;
    pub const MOTOR_OVERRIDE_SPEED_6: u8 = 11;
    pub const MOTOR_OVERRIDE_SPEED_7: u8 = 12;
    pub const SET_COMMAND_OVERRIDE: u8 = 13;
    pub const SET_STATE_MASK: u8 = 14;
    pub const SET_STATE_DELAY: u8 = 15;
    pub const SET_SD_WRITE_DELAY: u8 = 16;
    pub const SET_LED: u8 = 17;
    pub const SET_SERIAL_RC: u8 = 18;
    pub const SET_CARD_RECORDING: u8 = 19;
    pub const SET_PARTIAL_EEPROM_DATA: u8 = 20;
    pub const REINIT_PARTIAL_EEPROM_DATA: u8 = 21;
    pub const REQ_PARTIAL_EEPROM_DATA: u8 = 22;
    pub const REQ_CARD_RECORDING_STATE: u8 = 23;
    pub const SET_PARTIAL_TEMPORARY_CONFIG: u8 = 24;
    pub const SET_COMMAND_SOURCES: u8 = 25;
    pub const SET_CALIBRATION: u8 = 26;
    pub const SET_AUTOPILOT: u8 = 27;
    /// First bit the firmware does not define.
    pub const END_OF_COMMANDS: u8 = 28;
}

/// Bit for `SET_COMMAND_SOURCES`: accept serial (BLE/USB `SET_SERIAL_RC`) commands.
pub const SOURCE_SERIAL: u8 = 1;
/// Bit for `SET_COMMAND_SOURCES`: accept the cPPM radio receiver.
pub const SOURCE_RADIO: u8 = 2;

/// Fixed size of the `type + mask` header.
pub const HEADER_LEN: usize = 5;

/// Split a decoded payload into its type, mask and the remaining body.
pub fn parse_header(payload: &[u8]) -> Result<(MessageType, u32, &[u8]), Error> {
    if payload.len() < HEADER_LEN {
        return Err(Error::ShortPayload);
    }
    let kind = MessageType::from_u8(payload[0]).ok_or(Error::UnknownMessageType(payload[0]))?;
    let mask = u32::from_le_bytes([payload[1], payload[2], payload[3], payload[4]]);
    Ok((kind, mask, &payload[HEADER_LEN..]))
}

/// Body of a `SET_SERIAL_RC` subcommand: the setpoint the firmware feeds into its PID cascade.
///
/// Units are the same "stick counts" the cPPM receiver produces (`receiver.cpp`):
/// throttle `0..=4095`, pitch/roll/yaw `-2047..=2047`. The firmware does NOT clamp them
/// (`Control::calculateControlVectors`): out-of-range values scale the setpoint linearly.
/// What a count means depends on the stored config: with defaults, pitch/roll are
/// `30 deg / 2047` per count (angle mode) and yaw is `240 deg/s / 2047` per count (rate mode).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SerialRc {
    pub enabled: bool,
    pub throttle: i16,
    pub pitch: i16,
    pub roll: i16,
    pub yaw: i16,
    /// Bit 0 = AUX1 low (this is the arm request), 1 = AUX1 mid, 2 = AUX1 high, 3..=5 = AUX2.
    pub aux_mask: u8,
}

impl SerialRc {
    pub const WIRE_LEN: usize = 10;

    pub fn write_to(&self, out: &mut [u8; Self::WIRE_LEN]) {
        out[0] = u8::from(self.enabled);
        out[1..3].copy_from_slice(&self.throttle.to_le_bytes());
        out[3..5].copy_from_slice(&self.pitch.to_le_bytes());
        out[5..7].copy_from_slice(&self.roll.to_le_bytes());
        out[7..9].copy_from_slice(&self.yaw.to_le_bytes());
        out[9] = self.aux_mask;
    }

    pub fn parse(body: &[u8]) -> Result<Self, Error> {
        if body.len() < Self::WIRE_LEN {
            return Err(Error::ShortPayload);
        }
        let i = |a: usize| i16::from_le_bytes([body[a], body[a + 1]]);
        Ok(Self {
            // The firmware treats any non-zero byte as true.
            enabled: body[0] != 0,
            throttle: i(1),
            pitch: i(3),
            roll: i(5),
            yaw: i(7),
            aux_mask: body[9],
        })
    }
}

/// Builds a `Command` payload (header + selected subcommand fields).
///
/// Fields must be added in strictly ascending command-bit order because the firmware parses
/// them in that order and the mask carries no lengths.
pub struct CommandBuilder<'a> {
    buf: &'a mut [u8],
    len: usize,
    mask: u32,
    last_bit: Option<u8>,
}

impl<'a> CommandBuilder<'a> {
    pub fn new(buf: &'a mut [u8]) -> Result<Self, Error> {
        if buf.len() < HEADER_LEN {
            return Err(Error::BufferTooSmall);
        }
        buf[0] = MessageType::Command as u8;
        Ok(Self {
            buf,
            len: HEADER_LEN,
            mask: 0,
            last_bit: None,
        })
    }

    fn put(&mut self, bit: u8, data: &[u8]) -> Result<&mut Self, Error> {
        if bit >= cmd::END_OF_COMMANDS {
            return Err(Error::UnknownCommand(bit));
        }
        if self.last_bit.is_some_and(|l| bit <= l) {
            return Err(Error::OutOfOrder);
        }
        let end = self.len + data.len();
        if end > self.buf.len() {
            return Err(Error::BufferTooSmall);
        }
        self.buf[self.len..end].copy_from_slice(data);
        self.len = end;
        self.mask |= 1u32 << bit;
        self.last_bit = Some(bit);
        Ok(self)
    }

    /// Ask the board to answer with a `Response` message. No field data.
    pub fn request_response(&mut self) -> Result<&mut Self, Error> {
        self.put(cmd::REQ_RESPONSE, &[])
    }

    /// `1` = run one arming iteration (the firmware wants ~40 calls at 40 Hz), anything else = disarm.
    pub fn request_enable_iteration(&mut self, flag: u8) -> Result<&mut Self, Error> {
        self.put(cmd::REQ_ENABLE_ITERATION, &[flag])
    }

    /// Motor-override mode on/off. Do not use in flight; see `docs/PLAN.md` safety rules.
    pub fn set_command_override(&mut self, on: bool) -> Result<&mut Self, Error> {
        self.put(cmd::SET_COMMAND_OVERRIDE, &[u8::from(on)])
    }

    /// Select which state fields the board streams (bit numbers in [`crate::state::bit`]).
    pub fn set_state_mask(&mut self, mask: u32) -> Result<&mut Self, Error> {
        self.put(cmd::SET_STATE_MASK, &mask.to_le_bytes())
    }

    /// Period between state messages in ms. Values above 1000 turn state messages off.
    pub fn set_state_delay_ms(&mut self, ms: u16) -> Result<&mut Self, Error> {
        self.put(cmd::SET_STATE_DELAY, &ms.to_le_bytes())
    }

    pub fn set_serial_rc(&mut self, rc: &SerialRc) -> Result<&mut Self, Error> {
        let mut b = [0u8; SerialRc::WIRE_LEN];
        rc.write_to(&mut b);
        self.put(cmd::SET_SERIAL_RC, &b)
    }

    /// Bitmask of [`SOURCE_SERIAL`] / [`SOURCE_RADIO`].
    pub fn set_command_sources(&mut self, sources: u8) -> Result<&mut Self, Error> {
        self.put(cmd::SET_COMMAND_SOURCES, &[sources])
    }

    /// Write the mask into the header and return the finished payload.
    pub fn finish(self) -> &'a [u8] {
        self.buf[1..HEADER_LEN].copy_from_slice(&self.mask.to_le_bytes());
        let len = self.len;
        let buf: &'a [u8] = self.buf;
        &buf[..len]
    }
}

/// Reply to a command sent with `REQ_RESPONSE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Response {
    /// The command mask that was sent.
    pub mask: u32,
    /// Bit `i` is set when subcommand `i` was accepted. Bit 0 (`REQ_RESPONSE`) is never set.
    pub ack: u32,
}

impl Response {
    pub fn parse(payload: &[u8]) -> Result<Self, Error> {
        let (kind, mask, body) = parse_header(payload)?;
        if kind != MessageType::Response {
            return Err(Error::UnknownMessageType(kind as u8));
        }
        if body.len() < 4 {
            return Err(Error::ShortPayload);
        }
        Ok(Self {
            mask,
            ack: u32::from_le_bytes([body[0], body[1], body[2], body[3]]),
        })
    }

    pub fn accepted(&self, command_bit: u8) -> bool {
        command_bit < 32 && self.ack & (1u32 << command_bit) != 0
    }
}
