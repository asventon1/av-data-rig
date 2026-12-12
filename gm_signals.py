"""Candidate signal definitions for the 2009 Cadillac CTS high-speed CAN bus.

Adapted from opendbc's gm_global_a_powertrain.dbc, which targets newer GM cars.
Parked test 2026-12-06: steering_angle, brake_*, accel_pedal and engine_rpm
respond to the matching driver input.
Calibration drive 2026-12-06 (7.5 km against 1 Hz phone GPS): wheel speed and
yaw rate scales fitted to GPS; lateral_accel fitted to speed * yaw rate.
vehicle_speed reads about 2% above GPS, so prefer the wheel speeds.

opendbc's steering rate (1E5 27|12) and accelerator (1A1 55|8) stay at zero on
this car. Differentiate steering_angle for rate; the pedal is in 0C9 byte 4.

Turn signals: driver used both in the parked test and no matching bit changed,
so they do not appear to be broadcast on this bus.
"""
from typing import NamedTuple


class Signal(NamedTuple):
    can_id: int
    start: int      # DBC big-endian (Motorola) start bit
    length: int
    signed: bool
    scale: float
    unit: str


SIGNALS = {
    # LEFT IS NEGATIVE on this car (driver-confirmed), opposite to openpilot and
    # ISO 8855. Lock to lock is about -576..+576.
    "steering_angle": Signal(0x1E5, 15, 16, True, 0.0625, "deg"),
    # Left turns are NEGATIVE for both. Lateral accel includes road bank/tilt.
    "lateral_accel": Signal(0x1E9, 3, 12, True, 0.0161, "m/s^2"),
    "yaw_rate": Signal(0x1E9, 35, 12, True, 0.0650, "deg/s"),
    # opendbc uses 0.0311; GPS says 1.8% more. Unsigned: use gear for reverse.
    "wheel_fl": Signal(0x348, 7, 16, False, 0.03166, "km/h"),
    "wheel_fr": Signal(0x348, 23, 16, False, 0.03166, "km/h"),
    "wheel_rl": Signal(0x34A, 7, 16, False, 0.03166, "km/h"),
    "wheel_rr": Signal(0x34A, 23, 16, False, 0.03166, "km/h"),
    "vehicle_speed": Signal(0x3E9, 7, 16, False, 0.01, "mph"),
    "brake_pedal": Signal(0x0F1, 15, 8, False, 1, "counts"),
    "brake_pressed": Signal(0x0F1, 1, 1, False, 1, "bool"),
    "accel_pedal": Signal(0x0C9, 39, 8, False, 100 / 255, "%"),
    "gear": Signal(0x1F5, 27, 4, False, 1, "enum"),  # 1=P 2=R 3=N 4=D
    "engine_rpm": Signal(0x0C9, 15, 16, False, 0.25, "rpm"),
}


def decode(sig, data):
    """Return the scaled value, or None if the frame is too short."""
    total = len(data) * 8
    shift = total - ((sig.start // 8) * 8 + 7 - sig.start % 8) - sig.length
    if shift < 0:
        return None
    raw = (int.from_bytes(data, "big") >> shift) & ((1 << sig.length) - 1)
    if sig.signed and raw >> (sig.length - 1):
        raw -= 1 << sig.length
    return raw * sig.scale
