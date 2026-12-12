# Training labels

The model takes camera frames (plus current speed and a route command) and predicts the
car's future trajectory in its own frame. Labels are computed offline from the logs.

## Inputs

- Speed: CAN wheel speeds (preferred) or GPS Doppler speed (RMC).
- Yaw rate: CAN yaw rate sensor (preferred) or IMU gyro, once available.
- Fallback if neither yaw source exists yet: heading rate derived from GPS course over
  ground, smoothed (much noisier, low speed is unreliable).
- GPS position: for route commands, sanity checks and map plots only.

## Dead reckoning per frame

For each camera frame at time t0, integrate forward over the horizon H (e.g. 4 s):

```python
x = y = psi = 0.0
for k in range(int(H / dt)):
    t = t0 + k * dt
    v, w = speed(t), yaw_rate(t)
    psi += w * dt
    x += v * cos(psi) * dt
    y += v * sin(psi) * dt
    # x forward, y left, in the car's frame at t0
```

Each label starts fresh from its own frame, so errors don't accumulate across a drive.

## Steps

1. Interpolate speed and yaw rate onto a common timeline (`t_mono_ns`).
2. Remove gyro/yaw bias: average yaw rate whenever speed == 0, subtract (update at every stop).
3. Calibrate speed scale against GPS on long straight stretches (OBD/CAN speed often reads
   1-3% high).
4. Generate waypoints at fixed times (e.g. every 0.25 s to 4 s) for every frame.
5. Route command per frame from the GPS track: left / straight / right based on heading
   change over the next ~50 m at intersections.
6. Filter: drop stopped and reversing segments, missing-data gaps, and frames where the
   dead-reckoned path disagrees with GPS beyond a threshold.
7. Output: a manifest (frame path or video+index, t, speed, command, waypoints) as Parquet.

## Checks

- Overlay dead-reckoned stretches on the GPS track/map.
- Project the future path into the camera image using the camera mounting geometry from
  `config.yaml`; it should sit on the road and follow lanes through curves.
- Estimate camera-to-sensor latency per session by cross-correlating yaw rate with image
  rotation from optical flow; store the offset in the session's `meta.json`.
- Correct camera aim drift between sessions using the straight-road clip at session start.

## Transfer to the research AV

The AV will provide CAN wheel speed and an IMU, so the same pipeline and label format apply.
Predict trajectories, not steering angle, so labels transfer between vehicles.
