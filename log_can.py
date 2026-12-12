#!/usr/bin/env python3
"""Passively log every CAN frame with kernel receive timestamps.

Output is candump -L format, so can-utils (canplayer, log2asc) can read it:
    (unix_seconds) can0 1E5#46FF9080000070B4
Timestamps are CLOCK_REALTIME. A .json sidecar records the offset to
CLOCK_MONOTONIC at start and end, for aligning with camera timestamps.

The adapter is put in listen-only mode, so nothing is sent to the car.
"""
import argparse
import json
import signal
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

from gm_signals import SIGNALS, decode

SO_TIMESTAMPNS = 35
SO_RXQ_OVFL = 40
BITRATE = 500000


def link_info(iface):
    out = subprocess.run(["ip", "-details", "-json", "link", "show", iface],
                         capture_output=True, text=True, check=True).stdout
    link = json.loads(out)[0]
    can = link.get("linkinfo", {}).get("info_data", {})
    return ("UP" in link["flags"]
            and "LISTEN-ONLY" in can.get("ctrlmode", [])
            and can.get("bittiming", {}).get("bitrate") == BITRATE)


def ensure_listen_only(iface):
    if link_info(iface):
        return
    print(f"configuring {iface}: {BITRATE} bit/s, listen-only", flush=True)
    ip = ["sudo", "ip", "link", "set", iface]
    subprocess.run(ip + ["down"], check=True)
    subprocess.run(ip + ["type", "can", "bitrate", str(BITRATE), "listen-only", "on"], check=True)
    subprocess.run(ip + ["up"], check=True)
    if not link_info(iface):
        sys.exit(f"{iface} is not in listen-only mode; refusing to continue")


def clock_offset_ns():
    """CLOCK_REALTIME minus CLOCK_MONOTONIC."""
    a = time.monotonic_ns()
    real = time.time_ns()
    b = time.monotonic_ns()
    return real - (a + b) // 2


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-i", "--iface", default="can0")
    ap.add_argument("-n", "--name", default="drive", help="label used in the filename")
    ap.add_argument("-d", "--duration", type=float, help="seconds (default: until Ctrl-C)")
    ap.add_argument("-o", "--outdir", type=Path, default=Path(__file__).parent / "logs")
    args = ap.parse_args()

    ensure_listen_only(args.iface)
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
    sock.setsockopt(socket.SOL_SOCKET, SO_RXQ_OVFL, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    sock.bind((args.iface,))
    sock.settimeout(0.5)

    running = True

    def stop(*_):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    args.outdir.mkdir(parents=True, exist_ok=True)
    path = args.outdir / f"{time.strftime('%Y%m%d-%H%M%S')}_{args.name}.log"
    meta = {"iface": args.iface, "bitrate": BITRATE, "timestamp_clock": "CLOCK_REALTIME",
            "realtime_minus_monotonic_ns_start": clock_offset_ns()}
    print(f"logging to {path}", flush=True)

    by_id = {}
    for name, sig in SIGNALS.items():
        by_id.setdefault(sig.can_id, []).append((name, sig))
    latest = {}
    tty = sys.stdout.isatty()
    interval = 0.5 if tty else 10
    frames = last_frames = dropped = 0
    begin = last_status = time.monotonic()

    with open(path, "x") as f:
        while running:
            now = time.monotonic()
            if args.duration and now - begin >= args.duration:
                break
            if now - last_status >= interval:
                f.flush()
                rate = (frames - last_frames) / (now - last_status)
                g = lambda k: latest.get(k, float("nan"))
                line = (f"{now - begin:6.0f}s {rate:5.0f} fr/s drop {dropped} | "
                        f"steer {g('steering_angle'):7.1f} deg  yaw {g('yaw_rate'):6.1f} deg/s  "
                        f"wheel {g('wheel_rl'):5.1f} km/h  brake {g('brake_pedal'):3.0f}  "
                        f"gas {g('accel_pedal'):3.0f}  gear {g('gear'):2.0f}")
                print(("\r" + line + "\x1b[K") if tty else line, end="" if tty else "\n", flush=True)
                last_status, last_frames = now, frames
            try:
                frame, anc, _, _ = sock.recvmsg(16, 128)
            except TimeoutError:
                continue
            sec = nsec = None
            for level, kind, data in anc:
                if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS:
                    sec, nsec = struct.unpack("qq", data[:16])
                elif level == socket.SOL_SOCKET and kind == SO_RXQ_OVFL:
                    dropped = struct.unpack("I", data[:4])[0]
            if sec is None:
                sys.exit("kernel did not supply a receive timestamp")
            raw_id, dlc, data = struct.unpack("=IB3x8s", frame)
            data = data[:dlc]
            if raw_id & socket.CAN_EFF_FLAG:
                cid, text = raw_id & socket.CAN_EFF_MASK, f"{raw_id & socket.CAN_EFF_MASK:08X}"
            else:
                cid, text = raw_id & socket.CAN_SFF_MASK, f"{raw_id & socket.CAN_SFF_MASK:03X}"
            body = "R" if raw_id & socket.CAN_RTR_FLAG else data.hex().upper()
            f.write(f"({sec}.{nsec // 1000:06d}) {args.iface} {text}#{body}\n")
            frames += 1
            for name, sig in by_id.get(cid, ()):
                latest[name] = decode(sig, data)

    meta.update(realtime_minus_monotonic_ns_end=clock_offset_ns(), frames=frames,
                dropped=dropped, duration_s=round(time.monotonic() - begin, 3))
    path.with_suffix(".json").write_text(json.dumps(meta, indent=2) + "\n")
    print(f"\nsaved {frames} frames, {dropped} dropped: {path}")


if __name__ == "__main__":
    main()
