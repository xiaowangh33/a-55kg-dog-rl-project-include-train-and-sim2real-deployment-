#!/usr/bin/env python3
"""
Compare revolute joints between two URDF files (joint order, name, axis, limits).
Usage:
  python3 compare_dog_urdf.py /path/to/dog.urdf /path/to/dog2.urdf

If dog2.urdf is only on the Isaac assets machine, copy it next to dog.urdf and run locally.
"""
from __future__ import annotations

import argparse
import math
import sys
import xml.etree.ElementTree as ET


def parse_revolute(path: str) -> list[dict]:
    tree = ET.parse(path)
    root = tree.getroot()
    out: list[dict] = []
    for j in root.findall("joint"):
        if j.get("type") != "revolute":
            continue
        name = j.get("name")
        axis_el = j.find("axis")
        axis = axis_el.get("xyz", "1 0 0") if axis_el is not None else "1 0 0"
        lim = j.find("limit")
        lower = float(lim.get("lower", "nan")) if lim is not None else math.nan
        upper = float(lim.get("upper", "nan")) if lim is not None else math.nan
        parent = j.find("parent")
        child = j.find("child")
        out.append(
            {
                "name": name,
                "axis": tuple(float(x) for x in axis.split()),
                "lower": lower,
                "upper": upper,
                "parent": parent.get("link") if parent is not None else "",
                "child": child.get("link") if child is not None else "",
            }
        )
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("urdf_a", help="First URDF (e.g. PyBullet description/dog.urdf)")
    ap.add_argument("urdf_b", help="Second URDF (e.g. training dog2.urdf)")
    args = ap.parse_args()
    ja = parse_revolute(args.urdf_a)
    jb = parse_revolute(args.urdf_b)
    print(f"A: {args.urdf_a}  revolute joints: {len(ja)}")
    print(f"B: {args.urdf_b}  revolute joints: {len(jb)}")
    if len(ja) != len(jb):
        print("WARNING: different revolute joint counts.", file=sys.stderr)
    n = min(len(ja), len(jb))
    mismatches = 0
    for i in range(n):
        a, b = ja[i], jb[i]
        same_name = a["name"] == b["name"]
        same_axis = all(abs(x - y) < 1e-6 for x, y in zip(a["axis"], b["axis"]))
        if not same_name or not same_axis:
            mismatches += 1
            print(f"\n--- index {i} ---")
            if not same_name:
                print(f"  name:  A={a['name']!r}  B={b['name']!r}")
            if not same_axis:
                print(f"  axis:  A={a['axis']}  B={b['axis']}")
            print(f"  limits A [{a['lower']}, {a['upper']}]  B [{b['lower']}, {b['upper']}]")
    if mismatches == 0 and len(ja) == len(jb):
        print("\nOK: same count; names and axes match for pairwise order.")
    else:
        print(f"\nDone: {mismatches} rows differ (by pairwise index).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
