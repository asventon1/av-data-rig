#!/usr/bin/env python3
"""Render a drive as a video: GPS dot on OpenStreetMap, CAN data underneath.

Map tiles come from tile.openstreetmap.org and are cached in .tile_cache/.
The video shows exactly where the car went, so think before sharing it.
"""
import argparse
import math
import multiprocessing as mp
import subprocess
import time
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path

import cairo
import numpy as np
import requests
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import gaussian_filter1d, uniform_filter1d

from gm_signals import SIGNALS, decode

W, H, MAP_H = 1920, 1080, 640
ZOOM, TILE, FPS = 17, 256, 30
DT = 0.02
CACHE = Path(__file__).parent / ".tile_cache"
BG, CARD, INK, MUTED, GRID = "#191919", "#222222", "#efefef", "#9c9c9c", "#3a3a3a"
BLUE, ORANGE, MAP_BLUE = "#338ced", "#e76624", "#257de0"
MPH = 1 / 1.609344
GEARS = {1: "P", 2: "R", 3: "N", 4: "D"}
NAMES = ["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr", "yaw_rate", "steering_angle",
         "lateral_accel", "accel_pedal", "brake_pedal", "brake_pressed", "gear", "engine_rpm"]
D = {}      # drive data, shared with the workers by fork


# ---------- data ----------
def load_can(path):
    by_id = {}
    for n in NAMES:
        by_id.setdefault(SIGNALS[n].can_id, []).append(n)
    raw = {n: ([], []) for n in NAMES}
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
                continue
            for n in names:
                raw[n][0].append(stamp)
                raw[n][1].append(decode(SIGNALS[n], data))
    t = np.arange(max(r[0][0] for r in raw.values()), min(r[0][-1] for r in raw.values()), DT)
    out = {"t": t}
    for n, (ts, v) in raw.items():
        if n in ("gear", "brake_pressed"):
            out[n] = np.array(v)[np.clip(np.searchsorted(ts, t, side="right") - 1, 0, None)]
        else:
            out[n] = np.interp(t, ts, v)
    out["speed"] = (out["wheel_rl"] + out["wheel_rr"]) / 2 * MPH
    for n in ("lateral_accel", "yaw_rate"):     # 0.5 s average, display only
        out[n] = uniform_filter1d(out[n], 25)
    return out


def load_gps(path):
    """Unix times and Web Mercator pixel positions at ZOOM."""
    ns = {"g": "http://www.topografix.com/GPX/1/1"}
    pts = ET.parse(path).getroot().findall(".//g:trkpt", ns)
    t = np.array([datetime.fromisoformat(p.find("g:time", ns).text.replace("Z", "+00:00")).timestamp()
                  for p in pts])
    lat = np.radians([float(p.get("lat")) for p in pts])
    lon = np.radians([float(p.get("lon")) for p in pts])
    size = TILE * 2 ** ZOOM
    return t, np.c_[(lon / math.pi + 1) / 2 * size, (1 - np.arcsinh(np.tan(lat)) / math.pi) / 2 * size]


def place_dot(can, gt, gps):
    """GPS position at every CAN sample.

    GPS is 1 Hz and pauses at stops, so interpolate along distance driven
    rather than time; otherwise the dot would creep while the car is stopped.
    """
    dist = np.cumsum((can["wheel_rl"] + can["wheel_rr"]) / 2 / 3.6 * DT)
    ok = (gt >= can["t"][0]) & (gt <= can["t"][-1])
    if ok.sum() < 3:
        raise SystemExit("GPS track and CAN log do not overlap in time")
    gs, gps = np.interp(gt[ok], can["t"], dist), gps[ok]
    keep = [0]
    for i in range(1, len(gs)):
        if gs[i] - gs[keep[-1]] > 1.5:
            keep.append(i)
    gs, gps = gs[keep], gps[keep]
    return dist, PchipInterpolator(gs, gps)(np.clip(dist, gs[0], gs[-1]))


# ---------- map ----------
def build_map(cam):
    need = set()
    for x, y in cam[::25]:
        for i in range(int((x - W / 2 - 8) // TILE), int((x + W / 2 + 8) // TILE) + 1):
            for j in range(int((y - MAP_H / 2 - 8) // TILE), int((y + MAP_H / 2 + 8) // TILE) + 1):
                need.add((i, j))
    x0, y0 = min(i for i, _ in need), min(j for _, j in need)
    x1, y1 = max(i for i, _ in need) + 1, max(j for _, j in need) + 1
    surf = cairo.ImageSurface(cairo.FORMAT_RGB24, (x1 - x0) * TILE, (y1 - y0) * TILE)
    c = cairo.Context(surf)
    session = requests.Session()
    session.headers["User-Agent"] = "can-demo-video/1.0"
    fetched = 0
    for i, j in sorted(need):
        f = CACHE / str(ZOOM) / str(i) / f"{j}.png"
        if not f.exists():
            r = session.get(f"https://tile.openstreetmap.org/{ZOOM}/{i}/{j}.png", timeout=30)
            r.raise_for_status()
            if not r.content.startswith(b"\x89PNG"):
                raise SystemExit("map server did not return a PNG tile")
            f.parent.mkdir(parents=True, exist_ok=True)
            f.write_bytes(r.content)
            fetched += 1
            time.sleep(0.1)
        c.set_source_surface(cairo.ImageSurface.create_from_png(str(f)), (i - x0) * TILE, (j - y0) * TILE)
        c.paint()
    surf.flush()
    print(f"map: {len(need)} tiles, {fetched} downloaded", flush=True)
    return surf, np.array([x0 * TILE, y0 * TILE], float)


# ---------- drawing ----------
def col(c, h, a=1.0):
    c.set_source_rgba(*(int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)), a)


def text(c, x, y, s, size, color=INK, bold=False, align="l"):
    c.select_font_face("Noto Sans", cairo.FONT_SLANT_NORMAL,
                       cairo.FONT_WEIGHT_BOLD if bold else cairo.FONT_WEIGHT_NORMAL)
    c.set_font_size(size)
    adv = c.text_extents(s).x_advance
    c.move_to(x - {"l": 0, "c": adv / 2, "r": adv}[align], y)
    col(c, color)
    c.show_text(s)


def box(c, x, y, w, h, r):
    r = min(r, w / 2, h / 2)
    c.new_sub_path()
    c.arc(x + w - r, y + r, r, -math.pi / 2, 0)
    c.arc(x + w - r, y + h - r, r, 0, math.pi / 2)
    c.arc(x + r, y + h - r, r, math.pi / 2, math.pi)
    c.arc(x + r, y + r, r, math.pi, 1.5 * math.pi)
    c.close_path()


def card(c, x, y, w, h, title):
    box(c, x, y, w, h, 12)
    col(c, CARD)
    c.fill()
    text(c, x + 18, y + 30, title, 18, MUTED)


def level(c, x, y, w, frac, color):
    box(c, x, y, w, 16, 4)
    col(c, GRID)
    c.fill()
    if frac > 0.004:
        c.save()
        box(c, x, y, w, 16, 4)
        c.clip()
        c.rectangle(x, y, w * min(frac, 1), 16)
        col(c, color)
        c.fill()
        c.restore()


def centred(c, x, y, w, value, limit):
    """Bar growing left or right from zero; left means a left turn."""
    box(c, x, y, w, 16, 4)
    col(c, GRID)
    c.fill()
    mid, f = x + w / 2, max(-1, min(1, value / limit)) * w / 2
    c.rectangle(min(mid, mid + f), y, abs(f), 16)
    col(c, BLUE)
    c.fill()
    c.rectangle(mid - 1, y - 4, 2, 24)
    col(c, INK)
    c.fill()


def side(v, fmt, dead):
    return f"{fmt.format(abs(v))}" + ("" if abs(v) < dead else " L" if v < 0 else " R")


def draw_map(c, k):
    c.save()
    c.rectangle(0, 0, W, MAP_H)
    c.clip()
    ox, oy = np.round(D["cam"][k] - [W / 2, MAP_H / 2])
    c.set_source_surface(D["map"], D["org"][0] - ox, D["org"][1] - oy)
    c.paint()
    trail = D["pos"][:k + 1:10]
    c.set_line_join(cairo.LINE_JOIN_ROUND)
    c.set_line_cap(cairo.LINE_CAP_ROUND)
    for width, color, alpha in ((10, "#ffffff", 0.85), (6, MAP_BLUE, 0.9)):
        c.new_path()
        for x, y in trail:
            c.line_to(x - ox, y - oy)
        c.line_to(*(D["pos"][k] - [ox, oy]))
        c.set_line_width(width)
        col(c, color, alpha)
        c.stroke()
    x, y = D["pos"][k] - [ox, oy]
    c.arc(x, y, 30, 0, 2 * math.pi)
    col(c, MAP_BLUE, 0.2)
    c.fill()
    c.arc(x, y, 15, 0, 2 * math.pi)
    col(c, "#ffffff")
    c.fill()
    c.arc(x, y, 11, 0, 2 * math.pi)
    col(c, MAP_BLUE)
    c.fill()

    box(c, 24, 24, 260, 84, 12)
    col(c, BG, 0.88)
    c.fill()
    text(c, 42, 62, datetime.fromtimestamp(D["t"][k]).strftime("%-I:%M:%S %p"), 28, INK, True)
    text(c, 42, 92, f"{D['dist'][k] / 1609.344:.2f} mi   ·   {D['rate']:g}× speed", 18, MUTED)

    # whole-route inset
    iw, ih, pad = 210, 250, 18
    ix, iy = W - iw - 24, 24
    box(c, ix, iy, iw, ih, 12)
    col(c, BG, 0.88)
    c.fill()
    lo, hi = D["pos"].min(0), D["pos"].max(0)
    s = min((iw - 2 * pad) / (hi[0] - lo[0]), (ih - 2 * pad) / (hi[1] - lo[1]))
    off = np.array([ix + iw / 2, iy + ih / 2]) - (lo + hi) / 2 * s
    for pts, color in ((D["pos"][::50], "#6a6a6a"), (D["pos"][:k + 1:50], BLUE)):
        c.new_path()
        for p in pts:
            c.line_to(*(p * s + off))
        c.set_line_width(3)
        col(c, color)
        c.stroke()
    c.arc(*(D["pos"][k] * s + off), 6, 0, 2 * math.pi)
    col(c, "#ffffff")
    c.fill()

    note = "© OpenStreetMap contributors"
    c.select_font_face("Noto Sans")
    c.set_font_size(16)
    tw = c.text_extents(note).x_advance
    c.rectangle(W - tw - 20, MAP_H - 28, tw + 20, 28)
    col(c, "#ffffff", 0.85)
    c.fill()
    text(c, W - 10, MAP_H - 9, note, 16, "#333333", align="r")
    c.restore()


def draw_wheel(c, cx, cy, r, deg):
    c.save()
    c.translate(cx, cy)
    c.new_path()
    c.rotate(math.radians(deg))     # raw sign: positive is right, i.e. clockwise
    c.set_line_cap(cairo.LINE_CAP_ROUND)
    col(c, INK)
    c.set_line_width(11)
    c.arc(0, 0, r, 0, 2 * math.pi)
    c.stroke()
    c.set_line_width(9)
    for a in (0, math.pi / 2, math.pi):
        c.move_to(0, 0)
        c.line_to(r * math.cos(a), r * math.sin(a))
        c.stroke()
    c.arc(0, 0, r * 0.25, 0, 2 * math.pi)
    c.fill()
    col(c, ORANGE)
    c.set_line_width(11)
    c.set_line_cap(cairo.LINE_CAP_BUTT)
    c.arc(0, 0, r, -math.pi / 2 - 0.16, -math.pi / 2 + 0.16)
    c.stroke()
    c.restore()


def strip(c, x, y, w, h, title, series, k, lo, hi, ticks):
    """Last 60 s of one signal, newest at the right edge."""
    card(c, x, y, w, h, title)
    px, py, pw, ph = x + 70, y + 44, w - 96, h - 60
    ypos = lambda v: py + ph * (1 - (v - lo) / (hi - lo))
    for v, label in ticks:
        c.rectangle(px, round(ypos(v)), pw, 1)
        col(c, GRID)
        c.fill()
        text(c, px - 10, ypos(v) + 5, label, 15, MUTED, align="r")
    n = int(60 / DT)
    idx = np.arange(max(0, k - n), k + 1, 10)
    c.new_path()
    for i in idx:
        c.line_to(px + pw * (1 - (k - i) / n), ypos(min(hi, max(lo, series[i]))))
    c.set_line_width(2.5)
    c.set_line_join(cairo.LINE_JOIN_ROUND)
    col(c, BLUE)
    c.stroke()
    c.arc(px + pw * (1 - (k - idx[-1]) / n), ypos(min(hi, max(lo, series[idx[-1]]))), 5, 0, 2 * math.pi)
    c.fill()


def draw_panel(c, k):
    v = lambda n: float(D[n][k])
    c.rectangle(0, MAP_H, W, H - MAP_H)
    col(c, BG)
    c.fill()
    y, h = MAP_H + 16, 232

    card(c, 24, y, 350, h, "Speed")
    text(c, 218, y + 138, f"{v('speed'):.0f}", 112, INK, True, "r")
    text(c, 232, y + 138, "mph", 28, MUTED)
    text(c, 42, y + 208, "Gear", 18, MUTED)
    text(c, 92, y + 208, GEARS.get(int(v("gear")), "–"), 28, INK, True)
    text(c, 272, y + 208, f"{round(v('engine_rpm'), -1):.0f}", 28, INK, True, "r")
    text(c, 282, y + 208, "rpm", 18, MUTED)

    card(c, 390, y, 350, h, "Steering wheel")
    draw_wheel(c, 490, y + 134, 70, v("steering_angle"))
    text(c, 722, y + 146, side(v("steering_angle"), "{:.0f}°", 0.5), 38, INK, True, "r")

    card(c, 756, y, 350, h, "Pedals")
    text(c, 774, y + 78, "Accelerator", 20)
    text(c, 1088, y + 78, f"{v('accel_pedal'):.0f}%", 24, INK, True, "r")
    level(c, 774, y + 92, 314, v("accel_pedal") / 100, BLUE)
    pressed = v("brake_pressed") > 0
    text(c, 774, y + 162, "Brake", 20)
    text(c, 1088, y + 162, "Pressed" if pressed else "Released", 24, INK if pressed else MUTED, pressed, "r")
    level(c, 774, y + 176, 314, max(0, v("brake_pedal") - 5) / 145, ORANGE)

    card(c, 1122, y, 380, h, "Motion")
    text(c, 1140, y + 78, "Yaw rate", 20)
    text(c, 1484, y + 78, side(v("yaw_rate"), "{:.1f}°/s", 0.05), 24, INK, True, "r")
    centred(c, 1140, y + 92, 344, v("yaw_rate"), 30)
    text(c, 1140, y + 162, "Lateral accel", 20)
    text(c, 1484, y + 162, side(v("lateral_accel"), "{:.1f} m/s²", 0.05), 24, INK, True, "r")
    centred(c, 1140, y + 176, 344, v("lateral_accel"), 3)

    card(c, 1518, y, 378, h, "Wheel speeds (mph)")
    cx = 1707
    box(c, cx - 38, y + 50, 76, 164, 26)
    col(c, GRID)
    c.fill()
    box(c, cx - 28, y + 84, 56, 26, 8)
    col(c, CARD)
    c.fill()
    for n, sx, wy in (("wheel_fl", -1, 88), ("wheel_fr", 1, 88), ("wheel_rl", -1, 178), ("wheel_rr", 1, 178)):
        box(c, cx + sx * 44 - 7, y + wy - 18, 14, 36, 4)
        col(c, INK)
        c.fill()
        text(c, cx + sx * 66, y + wy + 11, f"{v(n) * MPH:.1f}", 30, INK, True, "l" if sx > 0 else "r")

    y2, h2 = y + h + 14, H - (y + h + 14) - 16
    strip(c, 24, y2, 928, h2, "Speed, last 60 s (mph)", D["speed"], k, 0, 45, ((0, "0"), (20, "20"), (40, "40")))
    strip(c, 968, y2, 928, h2, "Steering, last 60 s (degrees, right is up)", D["steering_angle"], k, -400, 400,
          ((-360, "360 L"), (0, "0"), (360, "360 R")))


def render(k):
    surf = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H)
    c = cairo.Context(surf)
    draw_map(c, k)
    draw_panel(c, k)
    surf.flush()
    return surf


def frame_bytes(k):
    return bytes(render(k).get_data())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", type=Path)
    ap.add_argument("--gpx", type=Path, required=True)
    ap.add_argument("--rate", type=float, default=8, help="playback speed-up (default 8)")
    ap.add_argument("--start", type=float, help="start, seconds into the log (default: just before moving)")
    ap.add_argument("--end", type=float, help="end, seconds into the log (default: just after stopping)")
    ap.add_argument("--still", type=float, nargs="+", help="only write PNGs at these log times")
    ap.add_argument("-o", "--out", type=Path)
    args = ap.parse_args()

    D.update(load_can(args.log), rate=args.rate)
    D["dist"], D["pos"] = place_dot(D, *load_gps(args.gpx))
    D["cam"] = gaussian_filter1d(D["pos"], 1.5 / DT, axis=0, mode="nearest")
    D["map"], D["org"] = build_map(D["cam"])
    n = len(D["t"])
    at = lambda s: int(np.clip(s / DT, 0, n - 1))
    moving = np.flatnonzero(D["speed"] > 0.5)
    first = at(args.start) if args.start is not None else max(0, moving[0] - at(12))
    last = at(args.end) if args.end is not None else min(n - 1, moving[-1] + at(12))
    out = args.out or args.log.with_name(args.log.stem + "_demo.mp4")

    if args.still:
        for s in args.still:
            p = out.with_name(f"{out.stem}_{s:g}.png")
            render(at(s)).write_to_png(str(p))
            print(p)
        return

    frames = np.arange(first, last, args.rate / FPS / DT).astype(int).tolist()
    print(f"rendering {len(frames)} frames, {len(frames) / FPS:.0f} s of video", flush=True)
    enc = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr0", "-s", f"{W}x{H}",
         "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-crf", "20", "-preset", "medium",
         "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)], stdin=subprocess.PIPE)
    with mp.get_context("fork").Pool(max(1, mp.cpu_count() - 4)) as pool:
        for i, buf in enumerate(pool.imap(frame_bytes, frames, chunksize=4)):
            enc.stdin.write(buf)
            if i % 600 == 0:
                print(f"  {i}/{len(frames)}", flush=True)
    enc.stdin.close()
    if enc.wait():
        raise SystemExit("ffmpeg failed")
    print(f"saved {out} ({out.stat().st_size / 1e6:.0f} MB)")


if __name__ == "__main__":
    main()
