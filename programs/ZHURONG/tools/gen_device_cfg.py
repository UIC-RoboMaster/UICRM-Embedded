#!/usr/bin/env python3
# Copyright (c) 2023-2024 BNU-HKBU UIC RoboMaster. GPL-3.0-or-later.
"""Validate device TOML files and generate a constexpr C++ table (Python 3.11)."""
import argparse
import copy
import json
import math
from pathlib import Path
import re
import sys
import tomllib

CHANNELS = ("v_a", "v_b", "i_referee", "i_a", "i_b")
TUNING = {
    "max_cap_voltage": (float, 0.001, 1000),
    "default_referee_power": (float, 0, 65535),
    "comm_timeout_ms": (int, 1, 0x7FFFFFFF),
    "adc_filter_alpha": (float, 0, 1),
    "ntc_over_temp_raw": (int, 0, 4095),
    "ntc_recover_raw": (int, 0, 4095),
    "buzzer_duty_percent": (int, 1, 50),
}


def keys(value, allowed, where):
    if not isinstance(value, dict):
        raise ValueError(f"{where}: expected table")
    unknown = value.keys() - set(allowed)
    if unknown:
        raise ValueError(f"{where}: unknown keys: {', '.join(sorted(unknown))}")


def number(value, kind, where, low=-3.4e38, high=3.4e38):
    valid = type(value) is int if kind is int else type(value) in (int, float)
    if not valid or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{where}: expected {kind.__name__} in [{low}, {high}]")


def validate(data, default=False):
    keys(data, ("calibration", "tuning") if default else
         ("serial", "revision", "note", "calibration", "tuning"), "root")
    keys(data.get("calibration", {}), CHANNELS, "calibration")
    for channel, values in data.get("calibration", {}).items():
        keys(values, ("gain", "bias"), f"calibration.{channel}")
        for name, value in values.items():
            number(value, float, f"{channel}.{name}")
            if name == "gain" and value == 0:
                raise ValueError(f"{channel}.gain: must not be zero")
    keys(data.get("tuning", {}), TUNING, "tuning")
    for name, value in data.get("tuning", {}).items():
        kind, low, high = TUNING[name]
        number(value, kind, name, low, high)
    if default:
        if set(data.get("calibration", {})) != set(CHANNELS) or any(
                set(data["calibration"][c]) != {"gain", "bias"} for c in CHANNELS):
            raise ValueError("default: all calibration gain/bias values required")
        if set(data.get("tuning", {})) != set(TUNING):
            raise ValueError("default: all tuning values required")
    else:
        if not isinstance(data.get("serial"), str) or not re.fullmatch(r"ZR-[0-9A-F]{8}", data["serial"]):
            raise ValueError("serial: expected ZR-XXXXXXXX (uppercase hex)")
        number(data.get("revision"), int, "revision", 0, 65535)
        if "note" in data and not isinstance(data["note"], str):
            raise ValueError("note: expected string")


def merged(default, overrides):
    result = copy.deepcopy(default)
    for channel, values in overrides.get("calibration", {}).items():
        result["calibration"][channel].update(values)
    result["tuning"].update(overrides.get("tuning", {}))
    if result["tuning"]["ntc_over_temp_raw"] >= result["tuning"]["ntc_recover_raw"]:
        raise ValueError("NTC trigger must be below recovery")
    return result


def cpp_float(value):
    text = format(value, ".12g")
    return text + ("f" if "." in text or "e" in text else ".0f")


def entry(data, serial="", revision=0):
    cal = ", ".join("{" + cpp_float(data["calibration"][c]["gain"]) + ", " +
                    cpp_float(data["calibration"][c]["bias"]) + "}" for c in CHANNELS)
    tune = ", ".join(cpp_float(data["tuning"][k]) if TUNING[k][0] is float else
                     str(data["tuning"][k]) + "U" for k in TUNING)
    sn = int(serial[3:], 16) if serial else 0
    return (f"{{0x{sn:08X}U, {json.dumps(serial)}, {revision}U, " +
            "{" + cal + "}, {" + tune + "}}")


def generate(directory, out):
    def load(path):
        with path.open("rb") as stream:
            return tomllib.load(stream)
    default = load(directory / "default.toml")
    validate(default, True)
    default = merged(default, {})
    devices, seen = [], set()
    for path in sorted(directory.glob("*.toml")):
        if path.name == "default.toml":
            continue
        try:
            data = load(path)
            validate(data)
            serial = data["serial"]
            if serial in seen:
                raise ValueError(f"duplicate SN: {serial}")
            seen.add(serial)
            if path.stem != serial:
                raise ValueError(f"serial {serial} does not match filename {path.name}")
            devices.append(entry(merged(default, data), serial, data["revision"]))
        except ValueError as error:
            raise ValueError(f"{path.name}: {error}") from error
    text = ('// Copyright (c) 2023-2024 BNU-HKBU UIC RoboMaster. GPL-3.0-or-later.\n'
            '// Generated; edit device_cfg/*.toml instead.\n#pragma once\n'
            '#include "device_config.h"\nnamespace zhurong {\n'
            f'inline constexpr DeviceConfig kDefaultConfig = {entry(default)};\n'
            'inline constexpr DeviceConfig kDeviceConfigs[] = {\n' +
            ',\n'.join(devices + [entry(default)]) + '\n};\n'
            f'inline constexpr unsigned kDeviceCount = {len(devices)}U;\n}}\n')
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(text, encoding="utf-8")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--cfg-dir", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    try:
        generate(a.cfg_dir, a.out)
    except (ValueError, OSError) as error:
        p.exit(1, f"configuration error: {error}\n")


if __name__ == "__main__":
    main()
