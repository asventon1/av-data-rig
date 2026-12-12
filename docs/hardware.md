# Hardware

## Vehicle

2009 Cadillac CTS (GM Global A, GMLAN). Has StabiliTrak, so it has a factory yaw rate
sensor (under the front passenger seat), a steering angle sensor and ABS wheel speed
sensors. GM service docs indicate the yaw and steering sensors share a separate chassis
CAN bus with the brake module (EBCM), which may or may not be exposed at the OBD port.

## Sensors and devices

| Device | Part | Interface | Notes |
|---|---|---|---|
| Computer | Raspberry Pi (model TBD) | - | Write recordings to a USB SSD, not the SD card |
| Cameras | 2 USB webcams (different models), behind the windshield | USB / V4L2 | Not a synced stereo pair. Lock focus and exposure if the camera allows it |
| CAN | DSD TECH SH-C30A (CANable, candleLight firmware) | USB, appears as `can0` via `gs_usb` | 500 kbps HS-CAN on OBD pins 6/14 |
| GPS | Stratux VK-162 (u-blox 7) | USB serial, NMEA | Usually `/dev/ttyACM0`. Default 1 Hz; can be configured up to ~10 Hz with UBX commands |
| IMU (optional, not bought) | Adafruit BNO085 | I²C | Backup yaw rate if CAN yaw is not reachable |
| Phone | User's phone | Wi-Fi, browser | Remote control and status only. Not a sensor |

## CAN wiring (OBD-II pigtail to CANable)

| OBD pin | Pigtail wire color (measured) | CANable terminal |
|---|---|---|
| 6 | Dark green | CAN_H |
| 14 | Brown/white | CAN_L |
| 5 | Yellow | GND |

All other pigtail wires are insulated and unconnected. Pin 16 (green/white) is unswitched
+12 V battery.

Full measured color map of the pigtail (colors are specific to this cable):

| Pin | Color | Pin | Color |
|---|---|---|---|
| 1 | Black | 9 | Grey |
| 2 | Brown | 10 | White |
| 3 | Red (no white stripe) | 11 | Pink |
| 4 | Orange | 12 | Light green |
| 5 | Yellow | 13 | Black/white |
| 6 | Dark green | 14 | Brown/white |
| 7 | Blue | 15 | Red/white |
| 8 | Purple | 16 | Green/white |

GM uses of the other OBD pins: 1 = single-wire GMLAN (33.3 kbps body bus), 3/11 = mid-speed
or object-detection CAN, **12/13 = chassis high-speed GMLAN on some GM vehicles** (may carry
yaw and steering; check for ~60 Ω between 12 and 13 with the car off).

## CANable settings

- R120 termination switch: **OFF** in the car (the bus is already terminated). ON only for
  bench tests with nothing else on the bus.
- Boot switch: OFF (normal mode).
- Bring up on the car:

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000 listen-only on
sudo ip link set can0 up
```

- The `gs_usb` driver does **not** support `restart-ms`; don't pass it.
- Verified: frames are received from the car on the OBD port.

## GPS

- Plug-and-play NMEA over USB serial. Read with `pyserial` + `pynmea2` (or `gpsd`).
- Log raw NMEA lines with Pi timestamps. Useful sentences: RMC (position, speed, course,
  UTC time), GGA (fix quality, satellites, HDOP), GSA.
- GPS UTC time can be used to correct the Pi's wall clock when there is no internet.

## Cameras

- Mounted on the ceiling behind the windshield. Record the mounting position (height above
  ground, offset from car centerline, distance behind front axle) in `config.yaml`.
- Exposure/focus drift between sessions changes what "straight ahead" looks like. Record
  10 s of straight road at the start of each session for aim correction.
- Pi 5 has no hardware H.264 encoder: prefer MJPEG straight from the webcam or a modest
  resolution (e.g. 640x480 to 1280x720) and check CPU load.

## Power

- Pi 5 needs a stable 5 V / 5 A supply. Use a proper car USB-C PD supply.
- Log CPU temperature; a Pi on the ceiling in a hot car will throttle.
