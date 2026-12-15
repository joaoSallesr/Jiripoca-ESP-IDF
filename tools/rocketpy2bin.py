#!/usr/bin/env python3
"""Convert the RocketPy "Hedy" flight (CATS avionics, real data) to a Jiripoca log, to test the view mode.

Input: directory with imu.csv, baro.csv, gnssInfo.csv and flightInfo.csv from
  https://github.com/RocketPy-Team/RocketPy/tree/master/data/rockets/hedy/cats_tust

Real data:  time, pressure, accelerometer, gyroscope, latitude/longitude.
Derived:    flight state (thresholds of flight_control.c), GPS altitude/velocity (from the CATS
            filtered height/velocity, above ground level).
Missing:    magnetometer, voltage and sAcc are written as 0.

Usage: python tools/rocketpy2bin.py INPUT_DIR OUTPUT.bin
"""
import csv
import os
import sys

from bin2csv import B4_NONE, FLAG_FINALIZED, HDR, MAGICS, SAVE

G = 9.80665
IDLE, BOOST, COAST, DROGUE, MAIN, LANDING = range(6)
T0_MS = 60000  # Simulated time since boot at liftoff (source time starts at -0.75 s)


def load(directory, name):
    with open(os.path.join(directory, name), newline="") as f:
        return list(csv.DictReader(f))


def i16(x):
    return max(-32768, min(32767, round(x)))  # Saturates like the sensor


def next_state(state, h, vz, az, apogee):
    """Flight (not bench) thresholds of flight_control.c. Returns the state whose condition holds now."""
    ok = {
        IDLE: az > 2 * G,
        BOOST: az < 2 * G,
        COAST: vz < 0.5 and h < apogee,
        DROGUE: vz < 0 and h < 450,
        MAIN: vz < -1 and h / -vz < 10,
    }.get(state, False)
    return state + 1 if ok else state


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    src, out = sys.argv[1:]
    imu, baro, info = (load(src, n) for n in ("imu.csv", "baro.csv", "flightInfo.csv"))
    gnss = load(src, "gnssInfo.csv")

    pre, flight = [], []
    state, since, apogee, g = IDLE, None, 0.0, -1
    for m, b, k in zip(imu, baro, info):
        ts = float(m["ts"])
        h, vz, az = float(k["height"]), float(k["velocity"]), float(k["acceleration"])
        apogee = max(apogee, h)

        if next_state(state, h, vz, az, apogee) != state:
            since = ts if since is None else since
            if ts - since >= 0.150:  # TRANSITION_THRESHOLD_MS
                state, since = state + 1, None
                print(f"T{ts:+8.2f} s  state {state}  h={h:.0f} m  vz={vz:.1f} m/s")
        else:
            since = None

        while g + 1 < len(gnss) and float(gnss[g + 1]["ts"]) <= ts:
            g += 1
        fix = g >= 0 and int(float(gnss[g]["satellites"])) > 0
        lat, lon = (round(float(gnss[g][c]) * 1e7) for c in ("latitude", "longitude")) if g >= 0 else (0, 0)

        # CATS reads -Y = up on the pad; the Jiripoca reads +Z = up: (x, y, z) = (X, Z, -Y)
        ax, ay, az_ = (float(m["Ax"]), float(m["Az"]), -float(m["Ay"]))
        gx, gy, gz = (float(m["Gx"]), float(m["Gz"]), -float(m["Gy"]))
        sample = SAVE.pack(T0_MS + round(ts * 1000), float(b["P"]), lat, lon, h, vz,
                           *(i16(a / G * 2048) for a in (ax, ay, az_)),
                           *(i16(w * 65.5) for w in (gx, gy, gz)),
                           0, 0, 0, 0, 0, int(fix), state)
        (pre if state == IDLE else flight).append(sample)

    # Same layout as the firmware: flight samples, then the pre-launch samples
    n = len(flight) + len(pre)
    header = HDR.pack(MAGICS[1], 2, HDR.size, SAVE.size, FLAG_FINALIZED, 0, n,
                      len(flight) if pre else B4_NONE, len(pre))
    with open(out, "wb") as f:
        f.write(header + b"".join(flight) + b"".join(pre))
    print(f"{out}: {n} samples ({len(pre)} pre-launch), {os.path.getsize(out)} bytes")


if __name__ == "__main__":
    main()
