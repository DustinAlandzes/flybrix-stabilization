//! Flybrix flight-board wire protocol (firmware 1.6.x), as implemented in `flybrix-firmware`:
//! `cobs.h`, `cobs.cpp`, `serial.h`, `serial_subcommands.h`, `serial_substates.h`.
//!
//! This is NOT a CRC-based protocol. A packet on the wire is
//!
//! ```text
//! COBS( xor_checksum(payload) , payload... , 0x00 )      // the final 0x00 is the frame delimiter
//! payload = message_type:u8 , mask:u32 , fields...        // all little-endian
//! ```
//!
//! See `docs/PROTOCOL.md` in the repository root for the full description and the list of
//! firmware quirks that this crate reproduces on purpose.
//!
//! The crate is `#![no_std]` and does not allocate. Callers provide all buffers.

#![no_std]
#![forbid(unsafe_code)]

pub mod cobs;
pub mod frame;
pub mod msg;
pub mod rc;
pub mod state;

/// Version of the additive state-bit-27 safety telemetry contract.
pub const SAFETY_PROTOCOL_VERSION: u8 = 1;

/// Errors for every fallible operation in this crate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The output buffer cannot hold the result.
    BufferTooSmall,
    /// COBS data ended in the middle of a block.
    Truncated,
    /// The frame decoded to zero bytes (no room for the checksum byte).
    Empty,
    /// XOR of the decoded bytes (checksum included) was not zero.
    ChecksumMismatch,
    /// A frame grew past the reader's capacity without a delimiter.
    Overflow,
    /// Payload shorter than the message requires.
    ShortPayload,
    /// Payload longer than the message allows (state bodies must match the mask exactly).
    BadLength,
    /// First payload byte is not a known message type.
    UnknownMessageType(u8),
    /// Command bit is not a command this firmware defines (must be < 28).
    UnknownCommand(u8),
    /// `CommandBuilder` fields must be added in strictly ascending command-bit order.
    OutOfOrder,
}

#[cfg(test)]
extern crate std;
