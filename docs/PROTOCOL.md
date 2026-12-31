# Flybrix wire protocol (firmware 1.6.x), as read from the source

Source of truth: `flybrix-firmware` at commit `527cac1` (`cobs.h`, `cobs.cpp`, `serial.h`, `serial_impl.h`,
`serial_subcommands.h`, `serial_substates.h`, `serialFork.cpp`, `receiver.cpp`, `command.cpp`, `control.cpp`).
The Flybrix/flybrix "modernization" repo has byte-identical copies of these files (checked with `diff`), so the
protocol below applies to both. `crates/flybrix-proto` implements it, and its tests use vectors produced by
compiling the firmware's own `cobs.cpp` (`scripts/gen-golden.sh`).

## What differs from the plan this repo started from

| Claim in the plan | What the firmware does |
|---|---|
| CRC-16/CCITT-FALSE | No CRC. One XOR checksum byte, placed first in the unencoded frame. |
| 20-byte `MSG_SETPOINT` / `MSG_TELEMETRY` structs | Variable-length messages: `type:u8, mask:u32, fields`. A setpoint (`SET_SERIAL_RC`) is 15 payload bytes, 18 on the wire. Telemetry length depends on a field mask. |
| `ext_proto` | No such symbol or file in the firmware or in Flybrix/flybrix. |
| An external-setpoint message might need adding | Not needed. `SET_SERIAL_RC` already takes throttle, pitch, roll, yaw and the aux (arm) bits. |
| Tether over micro-USB to benchmark | USB bytes are read into a buffer that nothing consumes (`usb_comm.read()` has no caller). USB is output only in this firmware. See "USB input" below. |

## Framing

```
wire  = COBS( checksum, payload..., 0x00 )       // the trailing 0x00 is the frame delimiter
checksum = XOR of all payload bytes              // receiver XORs everything incl. checksum and expects 0
```

COBS is standard except one quirk of the encoder (`cobsEncode`): when a block of exactly 254 non-zero bytes ends
right before the delimiter, it emits an extra `0x01` before the `0x00` (golden vector `cobs_run_253`). The
decoder accepts that and the standard form. `flybrix-proto` reproduces the encoder byte for byte.

Maximum size handled by the firmware reader: 1000 encoded bytes (`CobsReaderBuffer`). Longer frames are dropped.

## Message layout

All integers little-endian (Cortex-M4 native). Floats are IEEE-754 binary32.

```
payload = type:u8, mask:u32, body...
type    = 0 State, 1 Command, 2 Timelog, 3 DebugString, 4 HistoryData, 254 AutopilotWait, 255 Response
```

### Command (type 1), board receives

Bit `i` of `mask` selects subcommand `i`. Bodies follow in ascending bit order and carry no length, so a wrong
order or wrong size corrupts everything after it. `flybrix_proto::msg::CommandBuilder` enforces the order.

| bit | name | body |
|---|---|---|
| 0 | REQ_RESPONSE | none. Board replies with a Response. |
| 4 | REQ_ENABLE_ITERATION | `u8` (1 = one arming iteration, else disarm motors) |
| 13 | SET_COMMAND_OVERRIDE | `u8` (motor override, bench only) |
| 14 | SET_STATE_MASK | `u32` state field mask |
| 15 | SET_STATE_DELAY | `u16` ms between state messages (over 1000 = off) |
| 18 | **SET_SERIAL_RC** | `enabled:u8, throttle:i16, pitch:i16, roll:i16, yaw:i16, auxmask:u8` |
| 25 | SET_COMMAND_SOURCES | `u8`: bit0 serial, bit1 radio (cPPM) |

Other bits (EEPROM config, LED, SD card, calibration, autopilot) exist; see `serial_subcommands.h`.

`SET_SERIAL_RC` is the external-setpoint path. Units are the cPPM stick units from `receiver.cpp`:
throttle 0..4095, pitch/roll/yaw -2047..2047. In `Control::calculateControlVectors` the values are scaled linearly and
**not clamped**, so `pitch = 32767` asks for about 480 degrees. With the default config, pitch/roll are angle setpoints at
30 deg per full scale (`pitch_master` `command_to_value` = 30.0) and yaw is a rate setpoint at 240 deg/s per full scale
(yaw master is bypassed by default). These come from the stored config; read it from the board before trusting them.
`auxmask` bit 0 is AUX1 LOW, which is the arm request.

### State (type 0), board sends

`mask` selects fields; they follow in ascending bit order with no padding. Sizes in bytes:

| bit | field | size | | bit | field | size |
|---|---|---|---|---|---|---|
| 0 | MICROS u32 | 4 | | 13 | F_AND_T 4 x f32 | 16 |
| 1 | STATUS u16 | 2 | | 14..21 | 8 PID blocks (u32 + 5 x f32) | 24 each |
| 2 | V0 u16 (raw ADC) | 2 | | 22 | MOTOR_OUT 8 x u16 | 16 |
| 3 | I0 u16 | 2 | | 23 | KINE_ANGLE pitch, roll, yaw (rad) | 12 |
| 4 | I1 u16 | 2 | | 24 | KINE_RATE (rad/s) | 12 |
| 5 | ACCEL 3 x f32 | 12 | | 25 | KINE_ALTITUDE f32 (m) | 4 |
| 6 | GYRO 3 x f32 | 12 | | 26 | LOOP_COUNT u32 | 4 |
| 7 | MAG 3 x f32 | 12 | | 8 | TEMPERATURE u16 | 2 |
| 9 | PRESSURE u32 | 4 | | 10 | RX_PPM 6 x u16 | 12 |
| 11 | AUX_CHAN_MASK u8 | 1 | | 12 | COMMANDS 4 x i16 | 8 |

`STATUS` bits are in `flybrix_proto::rc::status` (ARMED = bit 10, NO_SIGNAL = bit 3, BATTERY_LOW = bit 11, ...).

### Response (type 255)

`type, mask` (echo of the command mask), then `ack:u32`: bit `i` set when subcommand `i` returned success.

## Link behaviour that affects the control design

Read from the code. None of it has been measured on hardware.

* **Transport.** The board talks to a Rigado BMD module over UART `Serial1` at 57600 baud (`serialFork.cpp`). The
  module is configured with AT commands (`at$uen`, `at$ubr 57600`, `at$ufc 00`) to be a pass-through UART. The
  BLE connection interval is chosen by the module and the central, not by this firmware, so the 15 ms / 30 ms
  figures in the plan cannot be confirmed from this repo.
* **Board to host throughput.** The `send bluetooth` task runs every 33 ms and sends one chunk of at most 20 bytes
  (`Bluetooth() : Channel(100,20)`, comment: "Rigado BMDWare limited to 20B each 30msec"). That is about 600 bytes/s.
  A state frame with `MICROS, STATUS, V0, KINE_ANGLE, KINE_RATE, KINE_ALTITUDE` is 43 bytes on the wire, so
  roughly 14 Hz at best. With about 20 body bytes it is roughly 20 Hz. Raw IMU (accel + gyro = 24 bytes) does not fit
  at 20-30 Hz. For high-rate logs use the on-board SD card (`SET_CARD_RECORDING`, up to ~200 Hz per the `SD state out`
  task) and merge by `MICROS` afterwards.
* **Host to board.** One `SET_SERIAL_RC` frame is 18 bytes (19 with the resync prefix), which fits one 20-byte
  write and takes about 3 ms on the 57600 baud UART. `bluetooth_get` drains the UART at 300 Hz and
  `bluetooth_processCommand` consumes **one** frame at 40 Hz. The reader keeps only the latest complete frame, so
  sending faster than 40 Hz drops frames and adds up to 25 ms of quantisation. Send at 20-40 Hz.
* **Corrupt frame poisons the next one.** `CobsReader::AppendToBuffer` does not reset after a checksum failure.
  The next frame's bytes are appended to the garbage and that frame fails too. Measured with the firmware's own
  reader (`tools/golden/gen_golden.cpp`): after one bad frame the next good frame is rejected unless a bare `0x00`
  is sent first, in which case it is accepted. `encode_frame_resync` adds that prefix. `FrameReader` in this crate
  resets cleanly and does not have the problem.
* **Timeout.** Each `SerialRc::query` (40 Hz tick) consumes the "fresh" flag. When no new frame arrived the tracker
  returns the cached command as `Waiting` for `refresh_delay_tolerance = 40` ticks, about 1 s, and then `Timeout`.
  The mux then falls through to the cPPM receiver if present, else a zero command. The effect of losing the link is
  therefore: hold the last setpoint for about 1 s, then zero throttle with no ramp. `flybrix-core` replaces this with a
  shorter timeout and a ramp. The board's own `FailRx` state (throttle x 0.99 per tick) only acts on a command that is
  already zero in this path.
* **Source priority.** `RcMux<SerialRc, Receiver>`: serial is source 0 and wins while it is fresh. A cPPM transmitter
  cannot override a live serial stream unless `SET_COMMAND_SOURCES` is changed, and that command also travels over BLE.
* **Arming.** The board arms itself when AUX1 is LOW: about 40 ticks of upright/stable checks, then
  `ThrottleLocked`, which needs throttle exactly 0 for more than 10 ticks before `Enabled`. After enabling it holds
  controls at zero for 80 ticks (2 s). A ground station must send throttle 0 with AUX1 LOW and wait for
  `STATUS.ARMED` in telemetry before raising throttle. Raising throttle early keeps it in `ThrottleLocked`.
* **Immediate stop.** Send `SET_SERIAL_RC` with the AUX1 LOW bit cleared (and optionally `REQ_ENABLE_ITERATION = 0`).
  The board goes to `Disabled` and calls `disableMotors()`. Stopping the stream is much slower (about 1 s).

## USB input

`USBComm::get()` appends bytes to a `CobsReaderBuffer`, but no code calls `usb_comm.read()`, so commands sent over
USB are ignored in this firmware. USB output is only active in `BLUETOOTH_MIRROR` mode, and the default mode is
`PERFORMANCE_REPORT`. To use a USB tether for bench tests, a patch like this is needed (untested sketch, not applied):

```cpp
// serialFork.h / serialFork.cpp
CobsReaderBuffer* usb_readData() { return usb_comm.read(); }
// serial.h / serial.cpp, next to processBluetoothCommand()
bool SerialComm::processUsbCommand() {
    CobsReaderBuffer* in = usb_readData();
    if (!in) return false;
    ProcessData(*in, true);
    return true;
}
// flybrix-firmware.ino: add a task {"process usb", usb_processCommand, hzToMicros(40)} and bump TASK_COUNT.
// Responses go through writeSerial(), which only reaches USB when usb_mode is BLUETOOTH_MIRROR.
```
