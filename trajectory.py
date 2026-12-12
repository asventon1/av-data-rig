#!/usr/bin/env python3
"""Turn a CAN log into a 50 Hz trajectory CSV by dead reckoning.

Uses rear wheel speed and yaw rate; yaw bias is re-estimated at every stop.
Output is ISO 8855 style: x forward, y left, LEFT POSITIVE for heading, yaw
rate, steering and lateral acceleration (the raw CAN signals are the opposite).
The origin is the rear axle centre at the start of the log.

With --gpx, also plots the path against a GPS track (rigid alignment only).
"""
import argparse
import datetime
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from gm_signals import SIGNALS, decode

DT = 0.02
NEEDED = ["wheel_rl", "wheel_rr", "yaw_rate", "steering_angle", "lateral_accel",
          "accel_pedal", "brake_pedal", "brake_pressed", "gear"]
REVERSE = 2


def load(path):
    by_id = {}
    for name in NEEDED:
        by_id.setdefault(SIGNALS[name].can_id, []).append(name)
    series = {name: ([], []) for name in NEEDED}
    with open(path) as f:
        for line in f:
            try:
                stamp, _, body = line.split()
                cid, data = body.split("#")
                names = by_id.get(int(cid, 16))
                if not names:
                    continue
                stamp, data = float(stamp[1:-1]), bytes.fromhex(data)
            except ValueError:
                continue  # remote frame or a truncated last line
            for name in names:
                value = decode(SIGNALS[name], data)
                if value is not None:
                    series[name][0].append(stamp)
                    series[name][1].append(value)
    missing = [n for n, (t, _) in series.items() if not t]
    if missing:
        raise SystemExit(f"log has no data for: {', '.join(missing)}")
    return {n: (np.array(t), np.array(v)) for n, (t, v) in series.items()}


def yaw_bias(t, speed, yaw):
    """Mean yaw reading at each stop over 2 s, interpolated in between."""
    edges = np.flatnonzero(np.diff(np.r_[0, speed < 0.01, 0]))
    times, values = [], []
    for a, b in zip(edges[::2], edges[1::2]):
        if b - a > 2 / DT:
            times.append(t[(a + b) // 2])
            values.append(yaw[a + 25:b - 25].mean())
    if not times:
        print("warning: no stop over 2 s, so yaw bias is not corrected")
        return np.zeros_like(t)
    return np.interp(t, times, values)


def compute(series):
    start = max(t[0] for t, _ in series.values())
    end = min(t[-1] for t, _ in series.values())
    t = np.arange(start, end, DT)

    def linear(name):
        return np.interp(t, *series[name])

    def hold(name):
        ts, v = series[name]
        return v[np.clip(np.searchsorted(ts, t, side="right") - 1, 0, None)]

    gear = hold("gear")
    speed = (linear("wheel_rl") + linear("wheel_rr")) / 2 / 3.6
    yaw = linear("yaw_rate")
    yaw_rate = -np.radians(yaw - yaw_bias(t, speed, yaw))
    v = np.where(gear == REVERSE, -speed, speed)
    heading = np.r_[0, np.cumsum((yaw_rate[1:] + yaw_rate[:-1]) / 2 * DT)]
    mid_h, mid_v = (heading[1:] + heading[:-1]) / 2, (v[1:] + v[:-1]) / 2
    return {
        "t_unix": t,
        "x_m": np.r_[0, np.cumsum(mid_v * np.cos(mid_h) * DT)],
        "y_m": np.r_[0, np.cumsum(mid_v * np.sin(mid_h) * DT)],
        "heading_rad": heading,
        "speed_mps": v,
        "yaw_rate_radps": yaw_rate,
        "steering_wheel_deg": -linear("steering_angle"),
        "lateral_accel_mps2": -linear("lateral_accel"),
        "accel_pedal_pct": linear("accel_pedal"),
        "brake_pedal_raw": linear("brake_pedal"),
        "brake_pressed": hold("brake_pressed"),
        "gear": gear,
    }


def load_gpx(path):
    """Return unix times and local east/north metres."""
    ns = {"g": "http://www.topografix.com/GPX/1/1"}
    pts = ET.parse(path).getroot().findall(".//g:trkpt", ns)
    t = np.array([datetime.datetime.fromisoformat(
        p.find("g:time", ns).text.replace("Z", "+00:00")).timestamp() for p in pts])
    lat = np.radians([float(p.get("lat")) for p in pts])
    lon = np.radians([float(p.get("lon")) for p in pts])
    e2, a = 0.00669438, 6378137.0
    w = 1 - e2 * np.sin(lat[0]) ** 2
    east = (lon - lon[0]) * a / np.sqrt(w) * np.cos(lat[0])
    north = (lat - lat[0]) * a * (1 - e2) / w ** 1.5
    return t, np.c_[east, north]


def compare(traj, gpx, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    gt, gps = load_gpx(gpx)
    ok = (gt >= traj["t_unix"][0]) & (gt <= traj["t_unix"][-1])
    if ok.sum() < 2:
        raise SystemExit("GPS track and CAN log do not overlap in time")
    gt, gps = gt[ok], gps[ok]
    path = np.c_[traj["x_m"], traj["y_m"]]
    at = np.c_[np.interp(gt, traj["t_unix"], path[:, 0]), np.interp(gt, traj["t_unix"], path[:, 1])]
    a, b = at - at.mean(0), gps - gps.mean(0)
    th = np.arctan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
    rot = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    fit = (path - at.mean(0)) @ rot.T + gps.mean(0)
    err = np.hypot(*((a @ rot.T) - b).T)
    print(f"whole-drive fit to GPS: rms {np.sqrt((err ** 2).mean()):.1f} m, max {err.max():.1f} m")

    ink, muted = "#0b0b0b", "#52514e"
    fig, ax = plt.subplots(figsize=(9, 8), facecolor="#fcfcfb")
    ax.set_facecolor("#fcfcfb")
    ax.plot(*gps.T, "o", ms=5, color="#eb6834", mec="#fcfcfb", mew=0.6, label="Phone GPS (1 Hz)")
    ax.plot(*fit.T, lw=2, color="#2a78d6", label="CAN dead reckoning")
    for p, text in ((fit[0], "Start"), (fit[-1], "End")):
        ax.plot(*p, "o", ms=9, color=ink, mec="#fcfcfb", mew=2, zorder=5)
        ax.annotate(text, p, xytext=(9, 7), textcoords="offset points", color=ink, weight="bold")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("East (m)", color=muted)
    ax.set_ylabel("North (m)", color=muted)
    ax.tick_params(colors=muted, length=0)
    ax.grid(color="#e1e0d9", lw=0.8)
    ax.set_axisbelow(True)
    ax.spines[:].set_visible(False)
    km = np.abs(traj["speed_mps"]).sum() * DT / 1000
    ax.set_title(f"CAN trajectory against GPS, {km:.1f} km", loc="left", color=ink, weight="bold")
    ax.legend(frameon=False, labelcolor=ink)
    fig.tight_layout()
    fig.savefig(out, dpi=140)
    print(f"plot: {out}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", type=Path)
    ap.add_argument("--gpx", type=Path, help="GPS track to compare against")
    args = ap.parse_args()
    traj = compute(load(args.log))
    out = args.log.with_name(args.log.stem + "_trajectory.csv")
    fmt = ["%.3f"] + ["%.4f"] * 2 + ["%.6f"] + ["%.4f"] * 6 + ["%d"] * 2
    np.savetxt(out, np.column_stack(list(traj.values())), delimiter=",", fmt=fmt,
               header=",".join(traj), comments="")
    print(f"{len(traj['t_unix'])} rows, {np.abs(traj['speed_mps']).sum() * DT / 1000:.2f} km: {out}")
    if args.gpx:
        compare(traj, args.gpx, args.log.with_name(args.log.stem + "_vs_gps.png"))


if __name__ == "__main__":
    main()
