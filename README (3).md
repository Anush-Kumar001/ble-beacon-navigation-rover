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

## Fingerprint data

All values are average RSSI in dBm, measured with the rover board facing +x and the four beacons at the corners of the 120 cm square: A (0, 0), B (120, 0), C (120, 120), D (0, 120). Beacons were 30 cm above the floor.

### Reference calibration

RSSI at 120 cm from each beacon: A = -80.8, B = -77.7, C = -81.3, D = -73.3 dBm. Path-loss exponent used: 2.5.

### Fingerprint map (26 points, used by the rover)

| # | X (cm) | Y (cm) | A (dBm) | B (dBm) | C (dBm) | D (dBm) |
|---|---|---|---|---|---|---|
| 1 | 15 | 15 | -58.8 | -76.8 | -72.6 | -70.2 |
| 2 | 15 | 45 | -65.4 | -74.8 | -68.6 | -69.7 |
| 3 | 15 | 75 | -69.0 | -70.1 | -78.0 | -66.8 |
| 4 | 15 | 105 | -80.7 | -67.9 | -68.6 | -60.8 |
| 5 | 45 | 15 | -66.4 | -70.5 | -73.9 | -74.9 |
| 6 | 45 | 45 | -67.1 | -67.6 | -66.6 | -77.8 |
| 7 | 45 | 75 | -74.3 | -67.9 | -65.6 | -76.7 |
| 8 | 45 | 105 | -74.3 | -72.2 | -67.2 | -63.2 |
| 9 | 75 | 15 | -73.7 | -66.1 | -80.3 | -75.9 |
| 10 | 75 | 45 | -75.7 | -70.2 | -70.2 | -68.2 |
| 11 | 75 | 75 | -72.6 | -74.3 | -67.0 | -67.6 |
| 12 | 75 | 105 | -72.9 | -81.9 | -66.5 | -71.5 |
| 13 | 105 | 15 | -77.9 | -63.4 | -71.4 | -72.6 |
| 14 | 105 | 45 | -70.9 | -74.7 | -72.6 | -76.7 |
| 15 | 105 | 75 | -73.7 | -76.0 | -65.4 | -72.3 |
| 16 | 105 | 105 | -79.8 | -73.2 | -56.1 | -69.7 |
| 17 | 60 | 60 | -66.4 | -72.2 | -67.7 | -68.7 |
| 18 | 30 | 30 | -56.2 | -75.8 | -72.4 | -70.0 |
| 19 | 90 | 30 | -79.1 | -67.6 | -69.6 | -76.8 |
| 20 | 90 | 90 | -70.9 | -76.7 | -58.2 | -78.1 |
| 21 | 30 | 90 | -80.8 | -75.6 | -78.0 | -56.1 |
| 22 | 50 | 20 | -70.4 | -69.7 | -77.6 | -74.4 |
| 23 | 100 | 60 | -76.2 | -79.2 | -75.6 | -73.6 |
| 24 | 60 | 100 | -72.5 | -69.4 | -67.2 | -61.9 |
| 25 | 20 | 60 | -70.2 | -67.9 | -72.5 | -68.9 |
| 26 | 60 | 45 | -72.4 | -67.4 | -70.3 | -73.6 |

The first 16 rows are a 4 × 4 grid (15, 45, 75, 105 cm). Rows 17 to 21 are extra points, and rows 22 to 26 are the test points. Rows 22 (50, 20) and 25 (20, 60) are the average of the 3-scan test below and a later scan.

### Test scans at five points (3 scans each)

| X (cm) | Y (cm) | Scan | A (dBm) | B (dBm) | C (dBm) | D (dBm) |
|---|---|---|---|---|---|---|
| 50 | 20 | 1 | -67.2 | -68.8 | -74.3 | -70.4 |
| 50 | 20 | 2 | -67.6 | -70.0 | -74.7 | -71.2 |
| 50 | 20 | 3 | -66.9 | -69.6 | -73.1 | -70.9 |
| 100 | 60 | 1 | -75.8 | -78.4 | -75.8 | -73.6 |
| 100 | 60 | 2 | -77.0 | -80.4 | -75.4 | -73.2 |
| 100 | 60 | 3 | -75.7 | -78.7 | -75.5 | -73.9 |
| 60 | 100 | 1 | -72.0 | -69.2 | -67.3 | -61.8 |
| 60 | 100 | 2 | -72.9 | -69.9 | -67.1 | -62.1 |
| 60 | 100 | 3 | -72.6 | -69.0 | -67.2 | -61.8 |
| 20 | 60 | 1 | -72.7 | -68.5 | -69.1 | -69.1 |
| 20 | 60 | 2 | -72.4 | -67.9 | -68.8 | -70.0 |
| 20 | 60 | 3 | -71.1 | -67.5 | -69.2 | -70.0 |
| 60 | 45 | 1 | -73.1 | -67.6 | -70.0 | -72.5 |
| 60 | 45 | 2 | -71.7 | -67.2 | -70.0 | -75.5 |
| 60 | 45 | 3 | -72.5 | -67.3 | -70.8 | -72.8 |

### Retest scans

Two further scans were taken at (20, 60) and (50, 20) in a later session:

| X (cm) | Y (cm) | A (dBm) | B (dBm) | C (dBm) | D (dBm) | BLE fix (x, y) |
|---|---|---|---|---|---|---|
| 20 | 60 | -68.3 | -67.9 | -75.9 | -68.1 | 31, 47 |
| 50 | 20 | -73.7 | -69.8 | -81.2 | -78.0 | 74, 22 |

Position error with the fingerprint map: about 20 cm on average across these test points.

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
