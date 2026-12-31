//! Tests against vectors produced by the firmware's own C++ (`scripts/gen-golden.sh`).
//! If any of these fail, this crate no longer talks to the board.

use flybrix_proto::cobs::max_frame_len;
use flybrix_proto::frame::{decode_frame, encode_frame, encode_frame_resync, FrameReader};
use flybrix_proto::msg::{
    cmd, parse_header, CommandBuilder, MessageType, Response, SerialRc, SOURCE_SERIAL,
};
use flybrix_proto::state::{bit, body_len, decode_state, safety_mode};
use flybrix_proto::{Error, SAFETY_PROTOCOL_VERSION};

struct Vector {
    name: &'static str,
    payload: Vec<u8>,
    frame: Vec<u8>,
}

fn unhex(s: &str) -> Vec<u8> {
    if s == "-" {
        return Vec::new();
    }
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

fn vectors() -> Vec<Vector> {
    include_str!("golden_vectors.txt")
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| {
            let mut it = l.split_whitespace();
            Vector {
                name: it.next().unwrap(),
                payload: unhex(it.next().unwrap()),
                frame: unhex(it.next().unwrap()),
            }
        })
        .collect()
}

fn vector(name: &str) -> Vector {
    vectors().into_iter().find(|v| v.name == name).unwrap()
}

#[test]
fn encoder_is_byte_identical_to_firmware() {
    for v in vectors() {
        let mut out = vec![0u8; max_frame_len(v.payload.len())];
        let n = encode_frame(&v.payload, &mut out).unwrap();
        assert_eq!(&out[..n], &v.frame[..], "{}", v.name);
    }
}

#[test]
fn decoder_accepts_firmware_frames() {
    for v in vectors() {
        let mut scratch = vec![0u8; v.frame.len()];
        let got = decode_frame(&v.frame, &mut scratch).unwrap();
        assert_eq!(got, &v.payload[..], "{}", v.name);
    }
}

#[test]
fn reader_yields_each_firmware_frame_exactly_once() {
    for v in vectors() {
        let mut r = FrameReader::<1000>::new();
        let mut seen = Vec::new();
        for &b in &v.frame {
            if let Some(p) = r.push(b).unwrap() {
                seen.push(p.to_vec());
            }
        }
        assert_eq!(seen, vec![v.payload.clone()], "{}", v.name);
    }
}

#[test]
fn block_boundary_vector_has_firmware_extra_code_byte() {
    // 253 payload bytes + checksum = 254 non-zero bytes. Firmware: 0xFF block, then an extra 0x01, then 0x00.
    let v = vector("cobs_run_253");
    let n = v.frame.len();
    assert_eq!(v.frame[0], 0xFF);
    assert_eq!(&v.frame[n - 2..], &[0x01, 0x00]);
    assert_eq!(n, 254 + 3);
}

#[test]
fn set_serial_rc_builder_matches_firmware() {
    let cases = [
        (
            "set_serial_rc_basic",
            SerialRc {
                enabled: true,
                throttle: 1000,
                pitch: -100,
                roll: 200,
                yaw: 0,
                aux_mask: 1,
            },
        ),
        ("set_serial_rc_zeros", SerialRc::default()),
        (
            "set_serial_rc_extremes",
            SerialRc {
                enabled: true,
                throttle: 4095,
                pitch: -2047,
                roll: 2047,
                yaw: -2047,
                aux_mask: 0x3f,
            },
        ),
    ];
    for (name, rc) in cases {
        let v = vector(name);
        let mut buf = [0u8; 32];
        let mut b = CommandBuilder::new(&mut buf).unwrap();
        b.set_serial_rc(&rc).unwrap();
        let payload = b.finish();
        assert_eq!(payload, &v.payload[..], "{name}");

        let (kind, mask, body) = parse_header(payload).unwrap();
        assert_eq!(kind, MessageType::Command);
        assert_eq!(mask, 1 << cmd::SET_SERIAL_RC);
        assert_eq!(SerialRc::parse(body).unwrap(), rc);
    }
}

#[test]
fn set_serial_rc_frame_fits_one_20_byte_ble_write() {
    // The Rigado BMD UART bridge moves 20 bytes per BLE packet (firmware comment in flybrix-firmware.ino).
    let mut buf = [0u8; 32];
    let mut b = CommandBuilder::new(&mut buf).unwrap();
    b.set_serial_rc(&SerialRc {
        enabled: true,
        throttle: 4095,
        pitch: -2047,
        roll: 2047,
        yaw: -2047,
        aux_mask: 0x3f,
    })
    .unwrap();
    let payload = b.finish();
    let mut out = [0u8; 32];
    assert_eq!(encode_frame(payload, &mut out).unwrap(), 18);
    assert_eq!(encode_frame_resync(payload, &mut out).unwrap(), 19);
    assert_eq!(out[0], 0);
}

#[test]
fn combined_command_matches_firmware() {
    let v = vector("combined_state_mask_delay_serial_rc");
    let state_mask = (1u32 << bit::MICROS)
        | (1 << bit::STATUS)
        | (1 << bit::V0)
        | (1 << bit::KINE_ANGLE)
        | (1 << bit::KINE_RATE)
        | (1 << bit::KINE_ALTITUDE);
    let mut buf = [0u8; 64];
    let mut b = CommandBuilder::new(&mut buf).unwrap();
    b.set_state_mask(state_mask).unwrap();
    b.set_state_delay_ms(50).unwrap();
    b.set_serial_rc(&SerialRc {
        enabled: true,
        throttle: 2048,
        pitch: 0,
        roll: 0,
        yaw: 0,
        aux_mask: 1,
    })
    .unwrap();
    assert_eq!(b.finish(), &v.payload[..]);
}

#[test]
fn request_response_enable_override_sources_matches_firmware() {
    let v = vector("req_response_enable_iter_override_sources");
    let mut buf = [0u8; 64];
    let mut b = CommandBuilder::new(&mut buf).unwrap();
    b.request_response().unwrap();
    b.request_enable_iteration(1).unwrap();
    b.set_command_override(false).unwrap();
    b.set_command_sources(SOURCE_SERIAL).unwrap();
    assert_eq!(b.finish(), &v.payload[..]);
}

#[test]
fn builder_rejects_out_of_order_duplicate_and_unknown_fields() {
    let mut buf = [0u8; 64];
    let mut b = CommandBuilder::new(&mut buf).unwrap();
    b.set_serial_rc(&SerialRc::default()).unwrap();
    assert_eq!(b.set_state_delay_ms(10).err(), Some(Error::OutOfOrder));
    assert_eq!(
        b.set_serial_rc(&SerialRc::default()).err(),
        Some(Error::OutOfOrder)
    );

    let mut tiny = [0u8; 8];
    let mut b = CommandBuilder::new(&mut tiny).unwrap();
    assert_eq!(
        b.set_serial_rc(&SerialRc::default()).err(),
        Some(Error::BufferTooSmall)
    );
    assert_eq!(
        CommandBuilder::new(&mut [0u8; 4]).err(),
        Some(Error::BufferTooSmall)
    );
}

#[test]
fn state_decoder_matches_firmware_encoded_state() {
    let v = vector("state_angle_rate_alt");
    let (kind, mask, body) = parse_header(&v.payload).unwrap();
    assert_eq!(kind, MessageType::State);
    assert_eq!(body.len(), body_len(mask));
    let s = decode_state(mask, body).unwrap();
    assert_eq!(s.timestamp_us, Some(1_234_567));
    assert_eq!(s.status, Some(1 << 10));
    assert_eq!(s.v0_raw, Some(2900));
    let a = s.angle.unwrap();
    assert_eq!((a.pitch, a.roll, a.yaw), (0.05, -0.1, 1.5));
    let r = s.rate.unwrap();
    assert_eq!((r.pitch, r.roll, r.yaw), (0.0, 0.25, -0.5));
    assert_eq!(s.altitude, Some(0.75));
    assert_eq!(s.accel, None);

    assert_eq!(
        decode_state(mask, &body[1..]).err(),
        Some(Error::ShortPayload)
    );
    let mut long = body.to_vec();
    long.push(0);
    assert_eq!(decode_state(mask, &long).err(), Some(Error::BadLength));
}

#[test]
fn safety_state_extension_matches_firmware_framing() {
    let v = vector("state_safety_failsafe");
    let (kind, mask, body) = parse_header(&v.payload).unwrap();
    assert_eq!(kind, MessageType::State);
    assert_eq!(mask, 1 << bit::SAFETY);
    assert_eq!(body.len(), 2);
    let safety = decode_state(mask, body).unwrap().safety.unwrap();
    assert_eq!(safety.protocol_version, SAFETY_PROTOCOL_VERSION);
    assert_eq!(safety.core_mode, safety_mode::FAILSAFE);
}

#[test]
fn state_decoder_skips_unused_fields_by_size() {
    // ACCEL (12) + MOTOR_OUT (16) + LOOP_COUNT (4): the decoder must land on the right bytes.
    let mask = (1u32 << bit::ACCEL)
        | (1 << bit::MOTOR_OUT)
        | (1 << bit::LOOP_COUNT)
        | (1 << bit::SAFETY)
        | (1 << bit::PID_TX_SLAVE);
    let mut body = Vec::new();
    for f in [1.0f32, 2.0, 3.0] {
        body.extend_from_slice(&f.to_le_bytes());
    }
    body.extend_from_slice(&[0xAB; 24]); // PID_TX_SLAVE block, skipped
    for m in 0..8u16 {
        body.extend_from_slice(&(100 + m).to_le_bytes());
    }
    body.extend_from_slice(&77u32.to_le_bytes());
    body.extend_from_slice(&[SAFETY_PROTOCOL_VERSION, 1]);
    let s = decode_state(mask, &body).unwrap();
    assert_eq!(s.accel, Some([1.0, 2.0, 3.0]));
    assert_eq!(s.motor_out.unwrap()[7], 107);
    assert_eq!(s.loop_count, Some(77));
    assert_eq!(s.safety.unwrap().core_mode, 1);
}

#[test]
fn response_parses_firmware_message() {
    let v = vector("response_serial_rc_ack");
    let r = Response::parse(&v.payload).unwrap();
    assert_eq!(r.mask, (1 << cmd::REQ_RESPONSE) | (1 << cmd::SET_SERIAL_RC));
    assert!(r.accepted(cmd::SET_SERIAL_RC));
    assert!(!r.accepted(cmd::REQ_RESPONSE));
}

#[test]
fn bad_checksum_is_rejected_and_reader_recovers_on_next_frame() {
    let v = vector("set_serial_rc_basic");
    let mut bad = v.frame.clone();
    bad[5] ^= 0x10;
    let mut scratch = [0u8; 64];
    assert_eq!(
        decode_frame(&bad, &mut scratch).err(),
        Some(Error::ChecksumMismatch)
    );

    // A bad frame must not prevent the following delimiter-bounded frame from decoding.
    let mut r = FrameReader::<1000>::new();
    let mut errors = 0;
    for &b in &bad {
        if r.push(b).is_err() {
            errors += 1;
        }
    }
    assert_eq!(errors, 1);
    let mut got = None;
    for &b in &v.frame {
        if let Some(p) = r.push(b).unwrap() {
            got = Some(p.to_vec());
        }
    }
    assert_eq!(got.unwrap(), v.payload);
}

#[test]
fn truncated_and_empty_frames_are_errors() {
    let mut scratch = [0u8; 64];
    // Code byte promises 5 bytes, only 2 follow.
    assert_eq!(
        decode_frame(&[6, 1, 2], &mut scratch).err(),
        Some(Error::Truncated)
    );
    assert_eq!(decode_frame(&[0], &mut scratch).err(), Some(Error::Empty));
    assert_eq!(decode_frame(&[], &mut scratch).err(), Some(Error::Empty));
}

#[test]
fn reader_overflow_discards_valid_looking_suffix_through_delimiter() {
    let v = vector("set_serial_rc_basic");
    let mut r = FrameReader::<64>::new();
    for _ in 0..64 {
        assert_eq!(r.push(1).unwrap(), None);
    }
    assert_eq!(r.push(1).err(), Some(Error::Overflow));

    for &b in &v.frame[..v.frame.len() - 1] {
        assert_eq!(r.push(b).unwrap(), None);
    }
    assert_eq!(r.push(0).unwrap(), None);

    let mut got = None;
    for &b in &v.frame {
        if let Some(p) = r.push(b).unwrap() {
            got = Some(p.to_vec());
        }
    }
    assert_eq!(got.unwrap(), v.payload);
}

#[test]
fn round_trip_all_lengths_within_max_frame_len() {
    // Worst case for size: no zero bytes at all. Also try all-zero and a mixed pattern.
    for len in 0..=1000usize {
        for pattern in 0..3 {
            let payload: Vec<u8> = (0..len)
                .map(|i| match pattern {
                    0 => 1 + (i % 255) as u8,
                    1 => 0,
                    _ => {
                        if i % 7 == 0 {
                            0
                        } else {
                            1 + (i % 250) as u8
                        }
                    }
                })
                .collect();
            let mut out = vec![0u8; max_frame_len(len)];
            let n = encode_frame(&payload, &mut out).expect("max_frame_len must always be enough");
            assert!(n <= max_frame_len(len));
            assert_eq!(out[n - 1], 0, "frame ends with delimiter");
            assert!(
                out[..n - 1].iter().all(|&b| b != 0),
                "no zero inside a frame"
            );
            let mut scratch = vec![0u8; n];
            assert_eq!(
                decode_frame(&out[..n], &mut scratch).unwrap(),
                &payload[..],
                "len {len} pattern {pattern}"
            );
        }
    }
}

#[test]
fn encode_reports_buffer_too_small() {
    let mut out = [0u8; 5];
    assert_eq!(
        encode_frame(&[1, 2, 3, 4, 5], &mut out).err(),
        Some(Error::BufferTooSmall)
    );
    assert_eq!(
        encode_frame(&[1], &mut []).err(),
        Some(Error::BufferTooSmall)
    );
}
