#!/usr/bin/env python3
# Copyright (c) 2023-2024 BNU-HKBU UIC RoboMaster. GPL-3.0-or-later.
"""输入两组真实值、平均 ADC 码，输出两点校准 TOML。"""
import argparse
import math


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("channel", choices=["v_a", "v_b", "i_referee", "i_a", "i_b"])
    p.add_argument("--point", nargs=2, type=float, action="append", required=True,
                   metavar=("REAL", "ADC"))
    a = p.parse_args()
    if len(a.point) != 2:
        p.error("需要恰好两组 --point REAL ADC")
    (y1, x1), (y2, x2) = a.point
    if not all(math.isfinite(v) for v in (y1, x1, y2, x2)) or x1 == x2:
        p.error("点必须有限且 ADC 码不能相等")
    if not (0 <= x1 <= 4095 and 0 <= x2 <= 4095) or y1 == y2:
        p.error("ADC 平均码范围为 0..4095，真实值不能相等")
    gain = (y2 - y1) / (x2 - x1)
    print(f"[calibration.{a.channel}]\ngain = {gain:.12g}\nbias = {y1 - gain * x1:.12g}")


if __name__ == "__main__":
    main()
