# AV data collection rig

A Raspberry Pi in a 2009 Cadillac CTS records camera, CAN bus and GPS data to train an
end-to-end driving model (camera in, future trajectory out). It is a proof of concept for
a student research autonomous vehicle that will later have its own CAN and IMU.

The repo currently holds only context. Code is to be written from these docs:

- @docs/hardware.md: sensors, wiring, CAN setup, OBD pin colors
- @docs/design.md: software architecture, recorder, web UI, networking, session format
- @docs/labels.md: how training labels are generated offline from the logs

## Hard rules

- **Never transmit on the car's CAN bus.** On the car, `can0` is always brought up with
  `listen-only on`. No code path may call `send()` on a car-facing bus. Transmit only in
  explicitly named bench-test scripts, and those must refuse to run unless listen-only is
  off *and* a `--bench` flag is passed.
- Recording must never depend on the phone or web UI staying connected. The recorder is a
  separate service; the web server only sends it commands and reads its status.
- Every sample from every sensor is stamped with `time.monotonic_ns()` at the moment it is
  received on the Pi, plus wall-clock time. Never rely on a sensor's own clock alone.
- Raw data is written as received (append-only, flushed often) so a power cut loses at most
  a few seconds. Decoding and conversion happen offline.

## Conventions

- Python 3.11+, type hints, `ruff` for lint/format, `pytest` for tests.
- One process per sensor worker where it helps throughput (cameras), threads otherwise.
- Config in a single `config.yaml` (device paths, camera IDs, resolution, fps, bitrate,
  storage path). No hard-coded device paths in code.
- Sensors must be optional: the recorder runs and reports status with any subset present,
  so it can be developed on a laptop without the car.
- Target hardware is a Raspberry Pi running Raspberry Pi OS (64-bit). Development and the
  label pipeline also run on a Linux laptop.

## Open questions (ask the user before assuming)

- Exact Pi model (Pi 4 vs Pi 5 matters: the Pi 5 has no hardware H.264 encoder).
- Camera models and how they connect (currently two different USB webcams).
- Phone OS (iOS or Android).
- Which CAN IDs carry wheel speed, steering angle and yaw rate (not yet decoded).
- Whether the chassis CAN bus is present on OBD pins 12/13 (not yet checked).
