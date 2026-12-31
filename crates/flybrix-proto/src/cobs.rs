//! COBS exactly as `flybrix-firmware/cobs.cpp` does it.
//!
//! Differences from textbook COBS that matter for interoperability:
//! * The encoder is fed `checksum, payload..., 0x00` and the final zero becomes the frame delimiter.
//! * When a block reaches 254 non-zero bytes the encoder emits code `0xFF` and starts a new block.
//!   If that happens right before the end of the data, the firmware emits one extra `0x01` code
//!   byte ahead of the delimiter (see golden vector `cobs_run_253`). The decoder accepts both forms.
//!
//! The encoder here is byte-identical to the firmware for every input; golden vectors generated
//! from the firmware's own C++ guard that.

use crate::Error;

/// Streaming encoder. `push` every source byte (including the trailing `0x00`), then read `len()`.
pub(crate) struct Encoder<'a> {
    dst: &'a mut [u8],
    counter: usize,
    pos: usize,
}

impl<'a> Encoder<'a> {
    pub(crate) fn new(dst: &'a mut [u8]) -> Result<Self, Error> {
        if dst.is_empty() {
            return Err(Error::BufferTooSmall);
        }
        dst[0] = 0;
        Ok(Self {
            dst,
            counter: 0,
            pos: 1,
        })
    }

    fn alloc(&mut self) -> Result<usize, Error> {
        if self.pos >= self.dst.len() {
            return Err(Error::BufferTooSmall);
        }
        let p = self.pos;
        self.pos += 1;
        Ok(p)
    }

    pub(crate) fn push(&mut self, byte: u8) -> Result<(), Error> {
        if self.dst[self.counter] == 0xFE {
            self.dst[self.counter] = 0xFF;
            self.counter = self.alloc()?;
            self.dst[self.counter] = 0;
        }
        self.dst[self.counter] += 1;
        if byte != 0 {
            let p = self.alloc()?;
            self.dst[p] = byte;
        } else {
            self.counter = self.alloc()?;
            self.dst[self.counter] = 0;
        }
        Ok(())
    }

    /// Number of bytes written so far (the whole frame once the trailing zero was pushed).
    pub(crate) fn len(&self) -> usize {
        self.pos
    }
}

/// Decode `buf[..n]` in place. `buf[..n]` is the encoded data WITHOUT the 0x00 delimiter and must
/// not contain a 0x00. Returns the decoded length. Mirrors `cobsDecode` in the firmware.
pub(crate) fn decode_in_place(buf: &mut [u8], n: usize) -> Result<usize, Error> {
    let mut r = 0usize;
    let mut w = 0usize;
    let mut leftover = 0usize;
    let mut append_zero = false;
    while r < n {
        if leftover == 0 {
            if append_zero {
                buf[w] = 0;
                w += 1;
            }
            leftover = usize::from(buf[r]) - 1;
            r += 1;
            append_zero = leftover < 0xFE;
        } else {
            leftover -= 1;
            buf[w] = buf[r];
            w += 1;
            r += 1;
        }
    }
    if leftover != 0 {
        Err(Error::Truncated)
    } else {
        Ok(w)
    }
}

/// Upper bound on the encoded size (delimiter included) of a frame carrying `payload_len` bytes.
/// Tight for short payloads: a 15-byte command encodes to 18 bytes.
pub const fn max_frame_len(payload_len: usize) -> usize {
    payload_len + 4 + payload_len / 254
}
