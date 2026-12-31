# ground-station (not implemented)

Laptop-side software. Nothing here yet by design; see `docs/PLAN.md`, phases 0 to 3.

Planned pieces:

1. **Link tool** (phase 0): open the board's BLE UART, send `SET_SERIAL_RC` at 20-40 Hz, request telemetry, log timing and
   loss. Either a Rust binary using `flybrix-proto` with `btleplug`, or a small Python script using `bleak` that is checked
   against `crates/flybrix-proto/tests/golden_vectors.txt`.
2. **Pose tracker** (phase 2): camera, AprilTag, `solvePnP`, publishes `(t, x, y, z, yaw, valid)`.
3. **Outer loop** (phase 3): pose to setpoints, kill key, geofence, logging per the schema in the plan.

BLE only, on the local machine. Nothing is exposed to the network.
