#!/usr/bin/env python3
# Copyright (c) 2023-2024 BNU-HKBU UIC RoboMaster. GPL-3.0-or-later.
"""ZHURONG serial number, independent of host byte order."""
import argparse


def serial_value(words):
    if len(words) != 3 or any(not 0 <= w <= 0xFFFFFFFF for w in words):
        raise ValueError("UID requires three uint32 words")
    uid = b"".join(w.to_bytes(4, "little") for w in words)
    h = 0x811C9DC5
    for b in b"ZHURONG-SC" + uid:
        h = ((h ^ b) * 0x01000193) & 0xFFFFFFFF
    h ^= h >> 16
    h = (h * 0x85EBCA6B) & 0xFFFFFFFF
    h ^= h >> 13
    h = (h * 0xC2B2AE35) & 0xFFFFFFFF
    return h ^ (h >> 16)


def serial_string(words):
    return f"ZR-{serial_value(words):08X}"


def main():
    assert serial_string((0x80070020, 0x4B524319, 0x20303336)) == "ZR-095A70F7"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--uid", nargs=3, type=lambda s: int(s, 0), required=True)
    args = parser.parse_args()
    print(serial_string(args.uid))


if __name__ == "__main__":
    main()
