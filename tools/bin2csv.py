#!/usr/bin/env python3
"""Convert Jiripoca log files (.bin) to CSV on the PC.

Same output as the view mode download (/api/csv). Supports:
  - v2 files (file_header_t + save_t samples), pre-launch samples reordered to the start;
  - unfinalized v2 files (power loss): samples derived from file size;
  - legacy files without header (raw save_t array).

Usage:
  python tools/bin2csv.py flight3.bin [more.bin ...] [--raw] [-o OUTPUT_DIR]
"""
import argparse
import os
import struct
import sys

# Must match save_t in main/header.h (packed, little-endian)
SAVE = struct.Struct("<Ifiiff9h4B")
# Must match file_header_t in main/header.h
HDR = struct.Struct("<IHHHHIIII")
MAGICS = (0xABCD1234, 0xABCD5678)
FLAG_FINALIZED = 1
B4_NONE = 0xFFFFFFFF

STATES = ["IDLE", "BOOST", "COAST", "DROGUE", "MAIN", "LANDING", "LANDED", "FATAL"]
ACC_SCALE, GYRO_SCALE, MAG_SCALE = 1.0 / 2048.0, 1.0 / 65.5, 0.15

CSV_HEADER = ("time_ms,state,pressure_pa,latitude_deg,longitude_deg,gps_altitude_m,gps_vel_vertical_ms,"
              "accel_x_g,accel_y_g,accel_z_g,gyro_x_dps,gyro_y_dps,gyro_z_dps,mag_x_uT,mag_y_uT,mag_z_uT,"
              "voltage_v,gps_sacc_ms,gps_fix")
CSV_RAW_HEADER = ("time_ms,state,pressure_pa,latitude_1e7,longitude_1e7,gps_altitude_m,gps_vel_vertical_ms,"
                  "accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z,mag_x,mag_y,mag_z,voltage_x10,gps_sacc_x10,gps_fix")


def read_log(path):
    data = open(path, "rb").read()
    info = {"version": 1, "finalized": False, "b4_index": B4_NONE, "b4_count": 0}
    off, n = 0, len(data) // SAVE.size

    if len(data) >= HDR.size:
        magic, ver, hsize, ssize, flags, ts, count, b4i, b4c = HDR.unpack_from(data)
        if magic in MAGICS and hsize >= 8 and ssize > 0:
            if ssize != SAVE.size:
                raise ValueError(f"sample size {ssize} != {SAVE.size}: file written by a different firmware")
            info.update(version=ver, finalized=bool(flags & FLAG_FINALIZED), timestamp=ts)
            off = hsize
            by_size = (len(data) - hsize) // ssize
            n = count if (info["finalized"] and count <= by_size) else by_size
            if info["finalized"] and b4i != B4_NONE and b4c and b4i + b4c <= n:
                info.update(b4_index=b4i, b4_count=b4c)

    b4i, b4c = info["b4_index"], info["b4_count"]

    def phys(i):
        if not b4c:
            return i
        if i < b4c:
            return b4i + i
        j = i - b4c
        return j if j < b4i else j + b4c

    samples = [SAVE.unpack_from(data, off + phys(i) * SAVE.size) for i in range(n)]
    info["samples"] = n
    return info, samples


def fmt_row(s, raw):
    t, p, lat, lon, galt, gvz, ax, ay, az, gx, gy, gz, mx, my, mz, v, sacc, fix, st = s
    if raw:
        return f"{t},{st},{p:.2f},{lat},{lon},{galt:.2f},{gvz:.2f},{ax},{ay},{az},{gx},{gy},{gz},{mx},{my},{mz},{v},{sacc},{fix}"
    name = STATES[st] if st < len(STATES) else "UNKNOWN"
    return (f"{t},{name},{p:.2f},{lat / 1e7:.7f},{lon / 1e7:.7f},{galt:.2f},{gvz:.2f},"
            f"{ax * ACC_SCALE:.3f},{ay * ACC_SCALE:.3f},{az * ACC_SCALE:.3f},"
            f"{gx * GYRO_SCALE:.2f},{gy * GYRO_SCALE:.2f},{gz * GYRO_SCALE:.2f},"
            f"{mx * MAG_SCALE:.2f},{my * MAG_SCALE:.2f},{mz * MAG_SCALE:.2f},{v * 0.1:.1f},{sacc * 0.1:.1f},{fix}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+")
    ap.add_argument("--raw", action="store_true", help="raw sensor units (LSB) instead of converted units")
    ap.add_argument("-o", "--out", help="output directory (default: next to each input)")
    args = ap.parse_args()

    for path in args.files:
        try:
            info, samples = read_log(path)
        except (OSError, ValueError) as e:
            print(f"{path}: {e}", file=sys.stderr)
            continue
        base = os.path.splitext(os.path.basename(path))[0] + ("_raw" if args.raw else "") + ".csv"
        out = os.path.join(args.out or os.path.dirname(os.path.abspath(path)), base)
        with open(out, "w", newline="") as f:
            f.write((CSV_RAW_HEADER if args.raw else CSV_HEADER) + "\r\n")
            for s in samples:
                f.write(fmt_row(s, args.raw) + "\r\n")
        kind = "legacy (no header)" if info["version"] == 1 else f"v{info['version']}" + ("" if info["finalized"] else ", not finalized")
        print(f"{path}: {info['samples']} samples, {kind}, {info['b4_count']} pre-launch -> {out}")


if __name__ == "__main__":
    main()
