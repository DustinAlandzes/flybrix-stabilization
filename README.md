# flybrix-stabilization

A safety-gated attitude/throttle control path and local ground station for Flybrix. The Teensy 3.2 keeps the existing C++ drivers, AHRS, PID loops, mixing, motor PWM, and BLE setup. A small Rust core validates the legacy serial setpoints before the existing flight-control path consumes them.

The Rust/C++ integration, host tests, ARM link, offline ground station, and cross-repository checks run without hardware. Firmware upload, USB/BLE behavior, motor checks, measured link timing, thrust, and flight remain hardware work. Start with [docs/PROTOCOL.md](docs/PROTOCOL.md) and [docs/FIRMWARE_INTEGRATION.md](docs/FIRMWARE_INTEGRATION.md).

## Layout

```text
Cargo.toml, Cargo.lock       Rust workspace and committed dependency lock
rust-toolchain.toml          Rust 1.92.0 plus thumbv7em-none-eabi, rustfmt, and clippy
crates/flybrix-proto/        no_std Flybrix XOR/COBS protocol and shared constants
crates/flybrix-core/         no_std arming, watchdog, clamp, slew, and failsafe core
include/flybrix_core.h       committed cbindgen 0.29.2 C header
scripts/                     header, golden-vector, ABI, and firmware contract checks
tools/                       C++ generators and host FFI checks
ground-station/              local serial/BLE link, exact JSONL recording, replay, analysis
docs/PROTOCOL.md             implemented wire protocol and transport behavior
docs/FIRMWARE_INTEGRATION.md PlatformIO hook, task order, ABI, size, and hardware boundary
```

The legacy `SET_SERIAL_RC` command remains bit 18 with its 10-byte body and 18-byte wire frame. Safety telemetry is additive at state bit 27. Existing state masks retain their field order and size.

## Local environment

Project dependencies stay outside both repositories:

```sh
export PATH=/projects/sandbox/.tools/flybrix/cargo/bin:/projects/sandbox/.venvs/flybrix/bin:$PATH
export RUSTUP_HOME=/projects/sandbox/.tools/flybrix/rustup
export CARGO_HOME=/projects/sandbox/.tools/flybrix/cargo
export PLATFORMIO_CORE_DIR=/projects/sandbox/.tools/flybrix/platformio
```

The prepared Python environment includes OpenCV (`cv2`), CPU PyTorch, pytest, ruff, pyserial, bleak, and PlatformIO. The Rust tool directory includes Rust 1.92.0, the ARM target, rustfmt, clippy, and cbindgen 0.29.2.

## Verification

```sh
cd /projects/sandbox/flybrix-stabilization
cargo fmt --all -- --check
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo mcu
scripts/gen-header.sh --check
scripts/ffi-smoke.sh
scripts/gen-golden.sh --check /projects/sandbox/flybrix-firmware
scripts/check-firmware-contract.sh /projects/sandbox/flybrix-firmware
/projects/sandbox/.venvs/flybrix/bin/python -m pytest ground-station/tests -q
/projects/sandbox/.venvs/flybrix/bin/ruff check ground-station

cd /projects/sandbox/flybrix-firmware
scripts/host-tests.sh /projects/sandbox/flybrix-stabilization
scripts/verify-build.sh /projects/sandbox/flybrix-stabilization
```

The firmware verification performs a clean PlatformIO Teensy link, ARM attribute checks, section/map size reporting, and undefined-symbol inspection. The cross-repository checks compare the generated header, command/state constants, ABI and safety protocol versions, and C++-generated golden frames without modifying tracked files.

## Ground station

Install the package only into the project environment:

```sh
/projects/sandbox/.venvs/flybrix/bin/python -m pip install -e '/projects/sandbox/flybrix-stabilization/ground-station[test]'
```

The ground station provides local USB serial and Nordic UART BLE transports plus fake and replay transports. USB serial is the default bench path. BLE control is fail-closed unless the operator supplies the conspicuous `--allow-unverified-ble` hardware-validation override because pairing, bonding, encryption, and reconnect behavior remain unverified on Flybrix/Rigado hardware. It bounds attitude/throttle setpoints before encoding, waits for the telemetry-configuration ACK and fresh matching telemetry before periodic commands, requires explicit arming and fresh matching safety telemetry, holds throttle at zero until firmware `STATUS.ARMED`, sends immediate/final disarm bursts, and exposes no raw motor PWM or network control API. Raw receive chunks remain in JSONL logs, while receive packet metrics count complete decoded frames. Offline replay at speed zero uses virtual time and opens no hardware transport.

See [ground-station/README.md](ground-station/README.md) for commands and the safety model.

## Related repositories

* Integrated firmware: [DustinAlandzes/flybrix-firmware](https://github.com/DustinAlandzes/flybrix-firmware)
* Upstream modernization repository: [Flybrix/flybrix](https://github.com/Flybrix/flybrix)
