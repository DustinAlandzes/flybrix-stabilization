//! Framing: XOR checksum + COBS + 0x00 delimiter, plus a streaming reader.

use crate::cobs::{decode_in_place, Encoder};
use crate::Error;

/// XOR of all payload bytes. The firmware sends this as the first byte of the unencoded frame.
pub fn checksum(payload: &[u8]) -> u8 {
    payload.iter().fold(0, |acc, b| acc ^ b)
}

/// Encode `payload` into `out` as one wire frame (checksum, COBS, trailing 0x00).
/// Returns the number of bytes written. Size `out` with [`crate::cobs::max_frame_len`].
pub fn encode_frame(payload: &[u8], out: &mut [u8]) -> Result<usize, Error> {
    let mut enc = Encoder::new(out)?;
    enc.push(checksum(payload))?;
    for &b in payload {
        enc.push(b)?;
    }
    enc.push(0)?;
    Ok(enc.len())
}

/// Same as [`encode_frame`] but prefixed with a 0x00.
///
/// The leading delimiter terminates any partial frame left by dropped bytes before this frame.
/// Use this variant for every frame sent to the board over a lossy link.
pub fn encode_frame_resync(payload: &[u8], out: &mut [u8]) -> Result<usize, Error> {
    if out.is_empty() {
        return Err(Error::BufferTooSmall);
    }
    out[0] = 0;
    Ok(1 + encode_frame(payload, &mut out[1..])?)
}

/// Decode one frame (with or without its delimiter) into `scratch` and return the payload,
/// i.e. the bytes after the checksum. `scratch` must be at least as long as the frame.
pub fn decode_frame<'a>(frame: &[u8], scratch: &'a mut [u8]) -> Result<&'a [u8], Error> {
    let n = frame.iter().position(|&b| b == 0).unwrap_or(frame.len());
    if n > scratch.len() {
        return Err(Error::BufferTooSmall);
    }
    scratch[..n].copy_from_slice(&frame[..n]);
    finish(scratch, n)
}

fn finish(buf: &mut [u8], n: usize) -> Result<&[u8], Error> {
    let len = decode_in_place(buf, n)?;
    if len == 0 {
        return Err(Error::Empty);
    }
    if checksum(&buf[..len]) != 0 {
        return Err(Error::ChecksumMismatch);
    }
    Ok(&buf[1..len])
}

/// Byte-at-a-time frame reader (the Rust counterpart of the firmware's `CobsReader<N>`).
///
/// Bad and overlong frames are discarded through their delimiter, so one corrupted packet never
/// costs the next one. `N` bounds the encoded frame length; the firmware uses 1000.
pub struct FrameReader<const N: usize> {
    buf: [u8; N],
    len: usize,
    discarding: bool,
}

impl<const N: usize> Default for FrameReader<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> FrameReader<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
            discarding: false,
        }
    }

    /// Feed one byte. `Ok(Some(payload))` when a valid frame just completed; `Ok(None)` while
    /// more bytes are needed; `Err` when a frame was discarded. The payload borrows the reader
    /// and is valid until the next call.
    pub fn push(&mut self, byte: u8) -> Result<Option<&[u8]>, Error> {
        if self.discarding {
            if byte == 0 {
                self.discarding = false;
            }
            return Ok(None);
        }
        if byte != 0 {
            if self.len == N {
                self.len = 0;
                self.discarding = true;
                return Err(Error::Overflow);
            }
            self.buf[self.len] = byte;
            self.len += 1;
            return Ok(None);
        }
        let n = self.len;
        self.len = 0;
        if n == 0 {
            // Bare delimiter: either a resync prefix or an empty frame. Nothing to report.
            return Ok(None);
        }
        finish(&mut self.buf, n).map(Some)
    }
}
