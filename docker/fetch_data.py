#!/usr/bin/env python3
"""Fetch the folders the player reads from the official Oxford Radar RobotCar
"Large Sample" (126 s, public Google Drive link of the dataset's download page,
no account needed).

The zip is 10.75 GB. The player does not use the radar, the 2D lidars nor the raw
Velodyne images (it reads the .bin point clouds), so only the needed members are
read, with HTTP ranges. Resumable: members already on disk
with the right size are skipped; every member is checked against its CRC. Images and
clouds later than --seconds (default 116, the demo plays 115) are left out; the
timestamp lists are always complete. About 10 GB are transferred.

Usage: fetch_data.py <output folder> [--seconds N] [--list]
"""
import argparse
import collections
import concurrent.futures
import pathlib
import struct
import sys
import time
import zlib

import requests

FILE_ID = "1WQjdrC-FHDMTVfxqsxQfq6geGUAEbq3O"
URL = "https://drive.usercontent.google.com/download"
PARAMS = {"id": FILE_ID, "export": "download", "confirm": "t"}
WANTED = ("mono_left", "mono_right", "mono_rear", "stereo", "velodyne_left",
          "velodyne_right", "gps")
CHUNK = 64 * 1024 * 1024
GAP = 2 * 1024 * 1024  # unneeded bytes read through to save requests


def read_range(start, end):
    """Bytes start..end-1 of the remote zip, with retries."""
    for attempt in range(8):
        try:
            reply = requests.get(URL, params=PARAMS, timeout=120,
                                 headers={"Range": f"bytes={start}-{end - 1}"})
            if reply.status_code == 206 and len(reply.content) == end - start:
                return reply.content
            print(f"HTTP {reply.status_code} at {start}, attempt {attempt}")
        except requests.RequestException as error:
            print(f"{type(error).__name__} at {start}, attempt {attempt}")
        time.sleep(2 ** attempt)
    raise RuntimeError(f"range {start}-{end} could not be read")


def central_directory():
    """List of (name, method, crc, packed size, size, header offset)."""
    head = requests.get(URL, params=PARAMS, timeout=120,
                        headers={"Range": "bytes=0-0"})
    total = int(head.headers["Content-Range"].split("/")[1])
    tail = read_range(total - 70000, total)
    pos = tail.rfind(b"PK\x06\x06")
    if pos >= 0:
        size, offset = struct.unpack("<QQ", tail[pos + 40:pos + 56])
    else:
        pos = tail.rfind(b"PK\x05\x06")
        size, offset = struct.unpack("<II", tail[pos + 12:pos + 20])
    data = read_range(offset, offset + size)
    members, pos = [], 0
    while data[pos:pos + 4] == b"PK\x01\x02":
        method = struct.unpack("<H", data[pos + 10:pos + 12])[0]
        crc, packed, plain, n_name, n_extra, n_comment = struct.unpack(
            "<IIIHHH", data[pos + 16:pos + 34])
        start = struct.unpack("<I", data[pos + 42:pos + 46])[0]
        name = data[pos + 46:pos + 46 + n_name].decode()
        extra = data[pos + 46 + n_name:pos + 46 + n_name + n_extra]
        while len(extra) >= 4:
            kind, length = struct.unpack("<HH", extra[:4])
            if kind == 1:
                body = extra[4:4 + length]
                if plain == 0xFFFFFFFF:
                    plain, body = struct.unpack("<Q", body[:8])[0], body[8:]
                if packed == 0xFFFFFFFF:
                    packed, body = struct.unpack("<Q", body[:8])[0], body[8:]
                if start == 0xFFFFFFFF:
                    start = struct.unpack("<Q", body[:8])[0]
            extra = extra[4 + length:]
        members.append((name, method, crc, packed, plain, start))
        pos += 46 + n_name + n_extra + n_comment
    return members, offset


def folder_of(name):
    """Sensor a member belongs to: <sequence>/<sensor>[.timestamps|/...]."""
    parts = name.split("/")
    return parts[1].split(".")[0] if len(parts) > 1 else ""


def needed(name):
    """True for the files that the player opens."""
    if folder_of(name) not in WANTED:
        return False
    return not ("/velodyne_" in name and name.endswith(".png"))


def stamp_of(name):
    """Microseconds in the file name, or None for the lists and tables."""
    stem = pathlib.PurePosixPath(name).stem
    return int(stem) if stem.isdigit() else None


def save_block(block, out):
    """Download consecutive members in one request and unpack them."""
    first, last = block[0][5], block[-1][6]
    data = read_range(first, last)
    for name, method, crc, packed, _, start, _ in block:
        pos = start - first
        n_name, n_extra = struct.unpack("<HH", data[pos + 26:pos + 30])
        pos += 30 + n_name + n_extra
        body = data[pos:pos + packed]
        if method == 8:
            body = zlib.decompress(body, -15)
        if zlib.crc32(body) != crc:
            raise RuntimeError(f"CRC mismatch in {name}")
        path = out / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(body)
    return last - first


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=pathlib.Path)
    parser.add_argument("--seconds", type=float, default=116.0)
    parser.add_argument("--list", action="store_true")
    args = parser.parse_args()
    out = args.out.resolve()

    members, end = central_directory()
    ordered = sorted(members, key=lambda m: m[5])
    limits = [m[5] for m in ordered[1:]] + [end]
    files = [m + (limit,) for m, limit in zip(ordered, limits)
             if not m[0].endswith("/")]
    count, size = collections.Counter(), collections.Counter()
    for member in files:
        count[folder_of(member[0])] += 1
        size[folder_of(member[0])] += member[3]
    for key in sorted(count):
        print(f"{key:16s} {count[key]:6d} files {size[key] / 1e9:7.3f} GB")
    if args.list:
        return 0

    files = [m for m in files if needed(m[0])]
    begin = min(stamp_of(m[0]) for m in files if stamp_of(m[0]))
    last = begin + args.seconds * 1e6
    files = [m for m in files if (stamp_of(m[0]) or 0) <= last]
    blocks = []
    for member in files:
        path = (out / member[0]).resolve()
        if out not in path.parents:
            raise RuntimeError(f"unsafe name {member[0]}")
        if path.is_file() and path.stat().st_size == member[4]:
            continue
        if (blocks and 0 <= member[5] - blocks[-1][-1][6] <= GAP
                and member[6] - blocks[-1][0][5] <= CHUNK):
            blocks[-1].append(member)
        else:
            blocks.append([member])
    payload = sum(m[3] for m in files)
    print(f"needed files: {payload / 1e9:.2f} GB")
    total = sum(b[-1][6] - b[0][5] for b in blocks)
    print(f"to fetch: {total / 1e9:.2f} GB in {len(blocks)} requests")
    done = 0
    with concurrent.futures.ThreadPoolExecutor(3) as pool:
        jobs = [pool.submit(save_block, block, out) for block in blocks]
        for job in concurrent.futures.as_completed(jobs):
            done += job.result()
            print(f"{done / 1e9:.2f} / {total / 1e9:.2f} GB", flush=True)
    print("complete")
    return 0


if __name__ == "__main__":
    sys.exit(main())
