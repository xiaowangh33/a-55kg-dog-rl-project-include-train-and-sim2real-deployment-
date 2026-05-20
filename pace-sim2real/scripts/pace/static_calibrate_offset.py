#!/usr/bin/env python3
"""
static_calibrate_offset.py — Compute fixed URDF-to-real encoder offset from
C++ hardware calibration constants.

Reads: Mydog_integrated_hardware_interface.hpp calibration tables.
Output: Fixed per-joint offset (rad) mapping encoder reading to URDF zero.

The offset is derived from the calibration anchor:
    q_urdf = CALIB_URDF_RAD + SIGN * (counts - CALIB_ENCODER_COUNT) * RAD_PER_COUNT

At URDF zero (q_urdf = 0):
    counts_q0 = CALIB_ENCODER_COUNT (since CALIB_URDF_RAD = 0 for all joints)

The "encoder offset" in PACE terms is the RESIDUAL error after this calibration.
Since we can't measure it without external metrology, this script:
  1. Prints the current calibration values
  2. Shows encoder counts at URDF zero for each joint
  3. Shows the joint→slave→sign→calib→zero mapping
  4. Provides a method to estimate residual offset from PACE data
"""

import math
import sys
from dataclasses import dataclass
from typing import List, Tuple

# ── Calibration constants from Mydog_integrated_hardware_interface.hpp ──

ENCODER_COUNTS_PER_DEGREE = 4369.0
URDF_RAD_PER_ENCODER_COUNT = (math.pi / 180.0) / ENCODER_COUNTS_PER_DEGREE

# Deployment order: FL→FR→HL→HR, each HipX/HipY/Knee
DEPLOY_JOINT_NAMES = [
    "FL_HipX", "FL_HipY", "FL_Knee",
    "FR_HipX", "FR_HipY", "FR_Knee",
    "HL_HipX", "HL_HipY", "HL_Knee",
    "HR_HipX", "HR_HipY", "HR_Knee",
]

# PACE order: type-grouped HipX→HipY→Knee
PACE_JOINT_NAMES = [
    "FL_HipX", "FR_HipX", "HL_HipX", "HR_HipX",
    "FL_HipY", "FR_HipY", "HL_HipY", "HR_HipY",
    "FL_Knee", "FR_Knee", "HL_Knee", "HR_Knee",
]

CALIB_URDF_RAD = [
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
     0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
]

CALIB_ENCODER_COUNT = [
    -352855, 0, 0, -347850, 0, -6500,
    -351619, 0, 12, -351060, 0, 2950,
]

JOINT_ENCODER_TO_URDF_SIGN = [
     1, -1,  1,  -1,  1,  1,
     1, -1,  1,  -1, -1,  1,
]

JOINT_TO_SLAVE_MAP = [
    1, 2, 3, 12, 11, 10,
    6, 5, 4,  8,  9,  7,
]


@dataclass
class JointCalib:
    deploy_idx: int
    slave: int
    sign: int
    calib_enc: int
    calib_urdf: float
    enc_at_urdf_zero: int
    enc_zero_offset_deg: float


def build_calibration_table() -> List[JointCalib]:
    """Build per-joint calibration table from C++ constants."""
    table = []
    for di in range(12):
        sign = JOINT_ENCODER_TO_URDF_SIGN[di]
        calib_enc = CALIB_ENCODER_COUNT[di]
        calib_urdf = CALIB_URDF_RAD[di]
        # At URDF zero: q=0 → counts = CALIB_ENCODER_COUNT (since CALIB_URDF_RAD=0)
        enc_at_zero = calib_enc
        # Encoder offset in degrees (at URDF zero, how far is encoder from 0)
        enc_zero_offset_deg = enc_at_zero / ENCODER_COUNTS_PER_DEGREE
        table.append(JointCalib(
            deploy_idx=di,
            slave=JOINT_TO_SLAVE_MAP[di],
            sign=sign,
            calib_enc=calib_enc,
            calib_urdf=calib_urdf,
            enc_at_urdf_zero=enc_at_zero,
            enc_zero_offset_deg=enc_zero_offset_deg,
        ))
    return table


def encoder_to_urdf_rad(di: int, counts: int) -> float:
    """Convert encoder counts to URDF radians."""
    sign = JOINT_ENCODER_TO_URDF_SIGN[di]
    return CALIB_URDF_RAD[di] + sign * (counts - CALIB_ENCODER_COUNT[di]) * URDF_RAD_PER_ENCODER_COUNT


def urdf_to_encoder_counts(di: int, q_urdf: float) -> float:
    """Convert URDF radians to encoder counts."""
    sign = JOINT_ENCODER_TO_URDF_SIGN[di]
    return CALIB_ENCODER_COUNT[di] + sign * (q_urdf - CALIB_URDF_RAD[di]) / URDF_RAD_PER_ENCODER_COUNT


def estimate_residual_from_data(chirp_data_path: str) -> dict:
    """
    Estimate residual encoder offset from PACE chirp data.
    At the first data point (hold phase), the robot is at q_center.
    The difference between commanded position and actual position
    represents the combined effect of:
      - PD steady-state error (from friction + gravity)
      - Encoder calibration residual error
    This is an UPPER BOUND on the encoder residual.
    """
    try:
        import torch
        d = torch.load(chirp_data_path, weights_only=False)
        qd = d['des_dof_pos']  # commanded
        q  = d['dof_pos']      # actual
        # Mean error over first 100 ticks (hold phase)
        errors = {}
        for pi in range(12):
            mean_err = (q[:100, pi] - qd[:100, pi]).mean().item()
            rms_err = torch.sqrt(torch.mean((q[:100, pi] - qd[:100, pi])**2)).item()
            errors[PACE_JOINT_NAMES[pi]] = {"mean_rad": mean_err, "rms_rad": rms_err}
        return errors
    except ImportError:
        print("[WARN] torch not available, skipping residual estimation.")
        return {}
    except FileNotFoundError:
        print(f"[WARN] Data file not found: {chirp_data_path}")
        return {}


def main():
    table = build_calibration_table()

    print("=" * 120)
    print("  STATIC ENCODER CALIBRATION — URDF-to-Real Mapping")
    print("  Source: Mydog_integrated_hardware_interface.hpp")
    print("=" * 120)

    # ── Deployment order table ──
    print(f"\n{'di':>3s} {'joint':<16s} {'slave':>5s} {'sign':>4s} "
          f"{'calib_enc':>12s} {'calib_rad':>10s} {'enc@q=0':>12s} {'enc0_deg':>10s} "
          f"{'1°→enc':>8s} {'1enc→rad':>12s}")
    print("-" * 120)
    for cal in table:
        print(f"{cal.deploy_idx:3d} {DEPLOY_JOINT_NAMES[cal.deploy_idx]:<16s} "
              f"{cal.slave:5d} {cal.sign:+4d} "
              f"{cal.calib_enc:12d} {cal.calib_urdf:10.4f} "
              f"{cal.enc_at_urdf_zero:12d} {cal.enc_zero_offset_deg:10.1f} "
              f"{ENCODER_COUNTS_PER_DEGREE:8.0f} {URDF_RAD_PER_ENCODER_COUNT:12.6e}")

    # ── Conversion formulas ──
    print(f"\nConversion formulas:")
    print(f"  q_urdf = CALIB_URDF_RAD + SIGN × (counts - CALIB_ENCODER_COUNT) × {URDF_RAD_PER_ENCODER_COUNT:.6e}")
    print(f"  counts = CALIB_ENCODER_COUNT + SIGN × (q_urdf - CALIB_URDF_RAD) / {URDF_RAD_PER_ENCODER_COUNT:.6e}")
    print(f"  CALIB_URDF_RAD[i] = 0.0  for all joints (URDF zero = anchor point)")
    print(f"  CALIB_ENCODER_COUNT[i] = encoder reading when q_urdf = 0")

    # ── PACE order mapping ──
    print(f"\n{'='*60}")
    print(f"  PACE Order Mapping")
    print(f"{'='*60}")
    print(f"{'pi':>3s} {'PACE joint':<16s} {'deploy_i':>8s} {'deploy joint':<16s} {'slave':>5s} {'sign':>4s}")
    print("-" * 60)
    for pi in range(12):
        di = DEPLOY_JOINT_NAMES.index(PACE_JOINT_NAMES[pi])
        cal = table[di]
        print(f"{pi:3d} {PACE_JOINT_NAMES[pi]:<16s} {di:8d} {DEPLOY_JOINT_NAMES[di]:<16s} {cal.slave:5d} {cal.sign:+4d}")

    # ── Residual estimation from data (if available) ──
    print(f"\n{'='*60}")
    print(f"  Estimated Residual Encoder Offset (from chirp data hold phase)")
    print(f"  NOTE: This is an UPPER BOUND — includes PD steady-state error too.")
    print(f"{'='*60}")

    # Try to find data
    import os
    data_paths = [
        os.path.expanduser("~/pace-sim2real/data/mydog/kp_120/chirp_data.pt"),
        os.path.expanduser("~/pace-sim2real/data/mydog/kp_150/chirp_data.pt"),
    ]
    errors = None
    for p in data_paths:
        if os.path.exists(p):
            print(f"  Using: {p}")
            errors = estimate_residual_from_data(p)
            break
    if errors is None:
        print("  No chirp_data.pt found. Run after data collection.")
    else:
        print(f"  {'PACE index':>3s} {'joint':<16s} {'mean_err':>10s} {'rms_err':>10s}")
        print(f"  {'-'*43}")
        for pi in range(12):
            jn = PACE_JOINT_NAMES[pi]
            if jn in errors:
                e = errors[jn]
                print(f"  {pi:3d} {jn:<16s} {e['mean_rad']:10.4f} {e['rms_rad']:10.4f}")

    # ── How to use ──
    print(f"\n{'='*60}")
    print(f"  HOW TO USE THESE OFFSETS")
    print(f"{'='*60}")
    print(f"  1. The C++ code already applies the calibration above.")
    print(f"  2. GetJointPosition() returns URDF rad (already calibrated).")
    print(f"  3. If there is a RESIDUAL encoder error, it means the CALIB_ENCODER_COUNT")
    print(f"     values are slightly off for some joints.")
    print(f"  4. To measure residual: put robot in a known URDF pose (e.g. all joints")
    print(f"     at mechanical zero), read encoder counts, compare with expected counts.")
    print(f"  5. Residual (rad) = actual_q_urdf - expected_q_urdf_at_that_encoder_count")
    print(f"  6. This residual can be used as fixed offset in PACE PaceDCMotor.")
    print(f"  7. DO NOT use the hold-phase mean_error from above as encoder offset —")
    print(f"     it includes PD sag from gravity + friction.")


if __name__ == "__main__":
    main()
