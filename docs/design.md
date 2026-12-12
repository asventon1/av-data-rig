# Software design

## Overview

```
 phone browser ──Wi-Fi──> web server (FastAPI) ──commands/status──> recorder service
                                                                      ├── camera worker x2
                                                                      ├── CAN worker (can0)
                                                                      ├── GPS worker
                                                                      ├── IMU worker (optional)
                                                                      └── health monitor
                                                                             │
                                                                             v
                                                                    /mnt/ssd/sessions/<id>/
```

Two systemd services on the Pi:

1. **`rig-recorder`**: owns all sensors and writes sessions to disk. Starts at boot.
2. **`rig-web`**: serves the phone UI and a small JSON API. Talks to the recorder over a
   local socket or HTTP on localhost. Can restart without affecting a recording.

## Recorder

- States: `idle`, `recording`, `error`. Start/stop via command. Optional auto-start when GPS
  speed > ~2 m/s and auto-stop after N minutes stationary (configurable, off by default).
- Workers run continuously while sensors are attached (so status is live even when idle);
  they only write to disk while recording.
- Every record: `t_mono_ns` (`time.monotonic_ns()` at receipt on the Pi), `t_wall`
  (Unix time), plus the sensor payload.
- Losing a sensor mid-session must not stop the others. Log the gap and keep going;
  reconnect automatically.

### Session folder

```
sessions/2026-12-12T15-40-02_<name>/
  meta.json            # start/stop times, config snapshot, git hash, Pi model, notes
  cam0.mkv / cam0/     # video (MJPEG or H.264) or JPEG frames
  cam0_frames.csv      # frame_idx, t_mono_ns, t_wall
  cam1.mkv, cam1_frames.csv
  can.log              # raw frames: t_mono_ns, t_wall, arb_id, dlc, data_hex
  gps.nmea             # raw lines prefixed with t_mono_ns, t_wall
  imu.csv              # optional
  health.csv           # periodic: cpu temp, cpu %, disk free, per-sensor rates
  events.csv           # user markers from the UI ("bad data", "intersection", etc.)
```

Keep raw formats simple and append-only. Offline tools convert to whatever training needs.

## Web UI (phone)

One page, mobile-first, no build step needed (plain HTML/JS or a tiny framework):

- Big start/stop button, session name field, elapsed time.
- Status lights per sensor: green/amber/red with the number behind it
  (camera fps, CAN msgs/s, GPS fix type + satellites + HDOP, disk free, CPU temp).
- Low-res live preview from each camera (a few fps, JPEG snapshots or MJPEG).
- "Mark event" button that appends to `events.csv`.
- Session list with size and duration; downloads for GPS (GPX and CSV) and a zipped session.
- Poll status about once per second. The page must tolerate the connection dropping.

API sketch: `GET /api/status`, `POST /api/start {name}`, `POST /api/stop`,
`POST /api/mark {label}`, `GET /api/sessions`, `GET /api/sessions/{id}/gps.gpx`,
`GET /api/preview/{cam}.jpg`.

## Networking

- Primary: the Pi joins the phone's hotspot (gets internet and NTP time).
- Fallback: if the hotspot is not seen within ~30 s of boot, the Pi starts its own access
  point (NetworkManager `nmcli dev wifi hotspot`), UI at `http://10.42.0.1:8000`.
- Advertise `rig.local` with mDNS (avahi) so the phone doesn't need the IP.
- No public internet hosting. No HTTPS required, since the phone is not used as a sensor.

## Time

- Use `t_mono_ns` for all alignment between sensors within a session.
- Wall clock comes from NTP when on the hotspot, otherwise from GPS UTC (record which, in
  `meta.json`).

## Tooling for the laptop

- `tools/` scripts: copy sessions off the SSD, check a session (rates, gaps, sync), export
  GPS to GPX, plot a session (map + speed + CAN signal rates), and the label pipeline
  (see `labels.md`).
- A CAN exploration helper for decoding: list IDs with rates, and plot a chosen ID/byte
  range over time next to GPS speed, to find wheel speed, steering and yaw messages.
  Record decoded signals in `docs/can_signals.md`.

## Suggested build order

1. Config loader, session folder writer, CAN worker, recorder CLI (start/stop from terminal).
2. GPS worker, health monitor.
3. Camera workers with timestamps; check CPU load and dropped frames at chosen settings.
4. Web server + phone page.
5. systemd units, Wi-Fi fallback, mDNS.
6. Laptop tools: session check, GPX export, CAN exploration.
7. Label pipeline.
