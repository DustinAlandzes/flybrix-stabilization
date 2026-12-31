# Flybrix ground station

This package provides a local-only serial/BLE command link and offline JSONL replay and analysis. It has no HTTP, WebSocket, or other internet control interface. The live link sends bounded attitude/throttle setpoints through the legacy 18-byte `SET_SERIAL_RC` frame (19 bytes when the default parser-resync delimiter is included). It does not expose motor PWM or firmware motor override.

## Install

Use the project environment so dependencies stay outside both repositories:

```sh
/projects/sandbox/.venvs/flybrix/bin/python -m pip install -e '/projects/sandbox/flybrix-stabilization/ground-station[test]'
```

`pyserial` and `bleak` are imported only when their live transports connect. Replay and analysis do not open a serial port, BLE adapter, network socket, or other hardware.

## Offline replay and analysis

```sh
cd /projects/sandbox/flybrix-stabilization
/projects/sandbox/.venvs/flybrix/bin/python -m flybrix_ground_station.cli replay \
  ground-station/tests/fixtures/session.jsonl --speed 0 --normalize
/projects/sandbox/.venvs/flybrix/bin/python -m flybrix_ground_station.cli analyze \
  ground-station/tests/fixtures/session.jsonl
```

Speed zero uses virtual time and performs no wall-clock sleeps. JSONL receive records preserve exact raw transport chunks with monotonic nanoseconds and lowercase hex wire bytes; chunk boundaries are not treated as packets. Replay uses the production streaming decoder, and receive rate/jitter/gap metrics timestamp each complete decoded frame. Reports also contain observed transmit rate, ACK success, and FIFO-matched ACK RTT percentiles. ACK RTT is not command-to-effect latency; the latter requires hardware measurement. The tool does not claim a configured BLE interval or packet rate.

## Local live link

```sh
# Serial
flybrix-ground-station link --serial /dev/ttyUSB0 --rate 40 --log flight.jsonl

# Nordic UART Service over BLE, with standard UUID defaults
flybrix-ground-station link --ble AA:BB:CC:DD:EE:FF --rate 40

# Nonstandard characteristics may be supplied explicitly
flybrix-ground-station link --ble AA:BB:CC:DD:EE:FF \
  --service-uuid UUID --rx-uuid UUID --tx-uuid UUID
```

The scheduler accepts 20 through 40 Hz. Every live session starts latched disarmed. At the prompt, `arm` is accepted only after fresh protocol-version-1 safety telemetry arrives. `set ROLL PITCH YAW_RATE THROTTLE` updates bounded integer counts. Throttle remains zero until firmware safety mode and `STATUS.ARMED` both confirm arming. `kill` latches disarmed, immediately sends disabled AUX-clear frames, and closes. Another explicit `arm` sequence is required after every kill. Transport errors and orderly shutdown attempt a bounded final disarm burst; after a physical disconnect, delivery is recorded as unknown and safety relies on the firmware receipt-time watchdog.

Do not run live commands with propellers installed. Hardware upload, BLE/serial connection, motor, and flight tests are intentionally outside the automated checks.
