# BLE Beacon Navigation Rover (ESP32)

A 4-wheel-drive rover that locates itself inside a 120 cm × 120 cm arena using four BLE beacons and drives a square path from corner to corner. Position comes from BLE signal strength (RSSI fingerprinting); heading and turns come from a gyroscope.

## Features

- **Indoor positioning with four BLE beacons (A, B, C, D)** placed at the corners of the arena, scanned by the rover's ESP32.
- **RSSI fingerprinting:** a measured map of 26 reference points, matched with a weighted nearest-neighbour search. Path-loss trilateration is kept as a fallback.
- **Sensor fusion:** each BLE fix is blended with dead-reckoning (odometry) to smooth out noisy readings.
- **Gyro-controlled motion (MPU6050):** 90° turns and straight-line heading hold.
- **Obstacle stop** using a VL53L0X time-of-flight distance sensor.
- **Square-path modes:**
  - `sq`: gyro-only square (drive a side, turn left 90°, repeat).
  - `sqb`: square driven by the gyro, with a BLE position fix at every corner to correct the length of the next side.
  - `abcd`, `cw`, `ccw`, `go a|b|c|d`, `xy X Y`: waypoint navigation using the BLE fix.
- **Serial command interface** for calibration and testing (`scan`, `fp`, `zero`, `test`, `turn`, `stop`).
- Optional ESP-NOW link to send the rover's position to a gateway.

## Hardware

- ESP32 rover with a 4WD chassis and a dual H-bridge motor driver
- 4 × ESP32 BLE beacons (one per corner, same height)
- MPU6050 gyro/accelerometer
- VL53L0X distance sensor
- Battery pack for the motors

## How it works

1. **Calibration:** RSSI is measured at a reference distance from each beacon. A fingerprint table of RSSI vectors at known (x, y) points covers the arena.
2. **Localization:** the rover stops, scans for about 1 s, averages RSSI per beacon, and finds the closest fingerprints. The position is a weighted average of the best four matches.
3. **Fusion:** the BLE fix is blended with odometry (speed × time along the gyro heading).
4. **Motion:** the rover turns to the target heading with the gyro, drives in short steps with heading hold, and repeats until the corner is reached.

## Results (measured)

- BLE position error: about **20 cm average** on test points inside the 120 cm arena (individual points between 7 and 28 cm).
- Straight-line speed: about **41 cm/s** at the drive setting.
- RSSI was stable within a session (about 1 to 2 dB) but drifted 4 to 7 dB between sessions, which limits BLE accuracy.

## Getting started

1. Install the Arduino IDE with the ESP32 board package.
2. Install the library **Adafruit VL53L0X** (with Adafruit BusIO).
3. Set *Tools > Partition Scheme* to **Huge APP (3MB No OTA/1MB SPIFFS)**.
4. Open `rover_nav/rover_nav.ino` (the folder name must match the file name) and upload it.
5. Place the rover facing +x (toward the B side) and keep it still for about 2 s for gyro calibration.
6. Open the Serial Monitor at **115200** baud.

## Calibration steps

| Step | Command | What to set |
|---|---|---|
| Heading | `zero` | Run with the rover facing +x |
| Beacons | `scan` | Check that all four beacons are heard |
| Speed | `test` / `test slow` | `SPEED_DRIVE_CMPS`, `SPEED_SLOW_CMPS` |
| Turn | `turn` | `GYRO_SCALE` (real angle ÷ 90) |
| Wheel direction | `test` | `LEFT_SIGN`, `RIGHT_SIGN` |
| Drift | `test` | `LEFT_TRIM`, `RIGHT_TRIM` |
| Map | `fp X Y` | Add fingerprints in `fpTable` |

## Commands

```
sq            gyro-only square
sqb           square with BLE correction at each corner
abcd | cw | ccw | go a-d | xy X Y   waypoint navigation
scan          print RSSI, distances and position
fp X Y        record a fingerprint at X,Y (cm)
zero          set heading to 0
test          drive straight for 2 s to measure speed
turn          turn left 90 degrees (turn calibration)
stop          stop the rover
```

## Limitations and future work

- BLE RSSI is noisy and drifts between sessions, so position accuracy is about 20 to 25 cm.
- Distance on each side comes from time and speed, so it depends on battery level.
- Future work: wheel encoders for better odometry, a Kalman filter for the fusion, and automatic fingerprint re-calibration.

## License

MIT
