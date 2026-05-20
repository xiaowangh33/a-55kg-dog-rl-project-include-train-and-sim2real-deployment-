#!/usr/bin/env python3
"""
convert_native_to_pace.py — Convert C++ PACEChirpCollectState native log to
PACE/fit.py compatible chirp_data.pt.

Usage:
    python scripts/convert_native_to_pace.py <log_directory>
    python scripts/convert_native_to_pace.py logs/pace_chirp/20250101_120000

Input:
    <log_directory>/native_log.csv
    <log_directory>/metadata.json

Output:
    <log_directory>/chirp_data.pt  — torch.save dict with keys:
        time          Tensor[T_400Hz]        time in seconds
        des_dof_pos   Tensor[T_400Hz, 12]    commanded joint positions (PACE/Isaac order)
        dof_pos       Tensor[T_400Hz, 12]    measured joint positions (PACE/Isaac order)
        metadata      dict                   provenance and conversion parameters

Core principles:
    - des_dof_pos always comes from the actual held target recorded by C++,
      NEVER from theoretical chirp curve.
    - ZOH (zero-order hold) on held targets from native rate to 400Hz.
    - Linear interpolation on measured feedback from native rate to 400Hz.
    - Conversion from deployment order to PACE/Isaac order.
    - PACE fit.py is never modified.
"""

import argparse
import json
import math
import os
import sys
from pathlib import Path
from typing import Optional

import numpy as np
import pandas as pd
import torch

# ==========================================================================
#  Joint order definitions (must match C++ pace_chirp_collect_state.hpp)
# ==========================================================================

DEPLOY_JOINT_ORDER = [
    "FL_HipX", "FL_HipY", "FL_Knee",
    "FR_HipX", "FR_HipY", "FR_Knee",
    "HL_HipX", "HL_HipY", "HL_Knee",
    "HR_HipX", "HR_HipY", "HR_Knee",
]

PACE_JOINT_ORDER = [
    "FL_HipX", "FR_HipX", "HL_HipX", "HR_HipX",
    "FL_HipY", "FR_HipY", "HL_HipY", "HR_HipY",
    "FL_Knee", "FR_Knee", "HL_Knee", "HR_Knee",
]


def build_deploy_to_pace_map() -> np.ndarray:
    """deploy index -> pace index"""
    mapping = np.zeros(12, dtype=int)
    for di, name in enumerate(DEPLOY_JOINT_ORDER):
        mapping[di] = PACE_JOINT_ORDER.index(name)
    return mapping


def build_pace_to_deploy_map() -> np.ndarray:
    """pace index -> deploy index"""
    mapping = np.zeros(12, dtype=int)
    for pi, name in enumerate(PACE_JOINT_ORDER):
        mapping[pi] = DEPLOY_JOINT_ORDER.index(name)
    return mapping


# ==========================================================================
#  CSV column extraction
# ==========================================================================

def parse_csv_columns(df: pd.DataFrame):
    """
    Extract data arrays from native_log.csv DataFrame.
    Returns dict with all relevant arrays.
    """
    n_rows = len(df)

    # Time
    time_native = df["timestamp"].values.astype(np.float64)

    # Phase info
    phases = df["phase"].values
    is_cmd_update = df["is_command_update"].values.astype(np.int32)
    held_target_age = df["held_target_age"].values.astype(np.float64)

    # des_dof_pos in PACE order (already PACE in CSV)
    des_dof_pace = np.zeros((n_rows, 12), dtype=np.float64)
    for i in range(12):
        col = f"des_dof_pos_{i}"
        if col in df.columns:
            des_dof_pace[:, i] = df[col].values

    # Measured dof_pos in PACE order
    dof_pos_pace = np.zeros((n_rows, 12), dtype=np.float64)
    for i in range(12):
        col = f"dof_pos_{i}"
        if col in df.columns:
            dof_pos_pace[:, i] = df[col].values

    # Measured dof_vel in PACE order
    dof_vel_pace = np.zeros((n_rows, 12), dtype=np.float64)
    for i in range(12):
        col = f"dof_vel_{i}"
        if col in df.columns:
            dof_vel_pace[:, i] = df[col].values

    # Measured dof_tau in PACE order
    dof_tau_pace = np.zeros((n_rows, 12), dtype=np.float64)
    for i in range(12):
        col = f"dof_tau_{i}"
        if col in df.columns:
            dof_tau_pace[:, i] = df[col].values

    # Raw chirp in PACE order
    raw_chirp_pace = np.zeros((n_rows, 12), dtype=np.float64)
    for i in range(12):
        col = f"raw_chirp_pos_{i}"
        if col in df.columns:
            raw_chirp_pace[:, i] = df[col].values

    # kp/kd in deploy order
    kp = np.zeros((n_rows, 12), dtype=np.float64)
    kd = np.zeros((n_rows, 12), dtype=np.float64)
    for i in range(12):
        col_kp = f"kp_{i}"
        col_kd = f"kd_{i}"
        if col_kp in df.columns:
            kp[:, i] = df[col_kp].values
        if col_kd in df.columns:
            kd[:, i] = df[col_kd].values

    # des_dof in deploy order (actual commanded)
    des_dof_deploy = np.zeros((n_rows, 12), dtype=np.float64)
    for i in range(12):
        col = f"des_dof_deploy_{i}"
        if col in df.columns:
            des_dof_deploy[:, i] = df[col].values

    # dof_pos in deploy order (actual measured)
    dof_pos_deploy = np.zeros((n_rows, 12), dtype=np.float64)
    for i in range(12):
        col = f"dof_pos_deploy_{i}"
        if col in df.columns:
            dof_pos_deploy[:, i] = df[col].values

    # q_center in deploy order
    q_center_deploy = np.zeros(12, dtype=np.float64)
    for i in range(12):
        col = f"q_center_deploy_{i}"
        if col in df.columns:
            q_center_deploy[i] = df[col].iloc[0]

    # Error flag
    error_flag = np.zeros(n_rows, dtype=np.int32)
    if "error_flag" in df.columns:
        error_flag = df["error_flag"].values.astype(np.int32)

    return {
        "time_native": time_native,
        "phases": phases,
        "is_cmd_update": is_cmd_update,
        "held_target_age": held_target_age,
        "des_dof_pace": des_dof_pace,
        "dof_pos_pace": dof_pos_pace,
        "dof_vel_pace": dof_vel_pace,
        "dof_tau_pace": dof_tau_pace,
        "raw_chirp_pace": raw_chirp_pace,
        "kp": kp,
        "kd": kd,
        "des_dof_deploy": des_dof_deploy,
        "dof_pos_deploy": dof_pos_deploy,
        "q_center_deploy": q_center_deploy,
        "error_flag": error_flag,
    }


# ==========================================================================
#  Resampling
# ==========================================================================

def zero_order_hold_targets(
    time_native: np.ndarray,
    des_dof_pace_native: np.ndarray,
    is_cmd_update: np.ndarray,
    time_400hz: np.ndarray,
) -> np.ndarray:
    """
    ZOH expand held targets from native tick rate to 400Hz.
    For each native tick where is_cmd_update==1, the held target persists
    until the next command update.

    Between command updates, the target is held constant (ZOH).
    """
    n_400hz = len(time_400hz)
    des_dof_400hz = np.zeros((n_400hz, 12), dtype=np.float64)

    # For each 400Hz time point, find the most recent command update
    # and use its des_dof value
    cmd_times = time_native[is_cmd_update == 1]
    cmd_values = des_dof_pace_native[is_cmd_update == 1]

    if len(cmd_times) == 0:
        # No command updates — use first native row
        des_dof_400hz[:, :] = des_dof_pace_native[0, :]
        return des_dof_400hz

    for j in range(n_400hz):
        t = time_400hz[j]
        # Find last command update at or before t
        idx = np.searchsorted(cmd_times, t, side="right") - 1
        if idx < 0:
            idx = 0
        if idx >= len(cmd_times):
            idx = len(cmd_times) - 1
        des_dof_400hz[j, :] = cmd_values[idx, :]

    return des_dof_400hz


def linear_interpolate_feedback(
    time_native: np.ndarray,
    dof_pos_pace_native: np.ndarray,
    time_400hz: np.ndarray,
) -> np.ndarray:
    """Linear interpolation of measured feedback to 400Hz grid."""
    n_400hz = len(time_400hz)
    dof_pos_400hz = np.zeros((n_400hz, 12), dtype=np.float64)

    for j in range(12):
        dof_pos_400hz[:, j] = np.interp(
            time_400hz, time_native, dof_pos_pace_native[:, j]
        )

    return dof_pos_400hz


# ==========================================================================
#  Main conversion
# ==========================================================================

def convert(native_csv: str, metadata_json: str, output_pt: str,
            target_rate_hz: float = 400.0):
    """
    Convert native log to PACE chirp_data.pt.

    Args:
        native_csv: Path to native_log.csv
        metadata_json: Path to metadata.json
        output_pt: Path for output chirp_data.pt
        target_rate_hz: Target sample rate for PACE data (default 400 Hz)
    """
    # Load metadata
    with open(metadata_json) as f:
        metadata = json.load(f)

    # Load CSV
    df = pd.read_csv(native_csv)
    print(f"[INFO] Loaded native log: {len(df)} rows")

    # Extract data
    data = parse_csv_columns(df)

    time_native = data["time_native"]
    des_dof_pace_native = data["des_dof_pace"]
    dof_pos_pace_native = data["dof_pos_pace"]
    is_cmd_update = data["is_cmd_update"]
    des_dof_deploy = data["des_dof_deploy"]
    dof_pos_deploy = data["dof_pos_deploy"]

    # Validate: ensure des_dof_pace and des_dof_deploy are consistent
    deploy_to_pace = build_deploy_to_pace_map()
    for di in range(12):
        pi = deploy_to_pace[di]
        diff = np.max(np.abs(des_dof_pace_native[:, pi] - des_dof_deploy[:, di]))
        if diff > 0.01:
            print(f"  [WARN] deploy→pace mismatch for {DEPLOY_JOINT_ORDER[di]}: max diff={diff:.6f} rad")

    # Determine time range
    # Use only rows in chirp-related phases for the converted output
    # (ChirpExcitation phase is the main data we want)
    t_start = time_native[0]
    t_end = time_native[-1]

    # Generate uniform 400Hz time grid
    dt = 1.0 / target_rate_hz
    n_steps = int((t_end - t_start) / dt) + 1
    time_400hz = np.linspace(t_start, t_end, n_steps, dtype=np.float64)

    print(f"[INFO] Native time range: {t_start:.4f}s → {t_end:.4f}s ({len(time_native)} ticks)")
    print(f"[INFO] 400Hz time grid:   {time_400hz[0]:.4f}s → {time_400hz[-1]:.4f}s ({n_steps} steps)")
    print(f"[INFO] Native tick rate: ~{len(time_native) / (t_end - t_start):.1f} Hz")

    # Count command updates
    n_cmd_updates = np.sum(is_cmd_update)
    print(f"[INFO] Command updates:   {n_cmd_updates} (effective rate: ~{n_cmd_updates / (t_end - t_start):.1f} Hz)")

    # ZOH targets to 400Hz
    des_dof_400hz = zero_order_hold_targets(
        time_native, des_dof_pace_native, is_cmd_update, time_400hz
    )

    # Interpolate feedback to 400Hz
    dof_pos_400hz = linear_interpolate_feedback(
        time_native, dof_pos_pace_native, time_400hz
    )

    # Convert to torch tensors
    time_tensor = torch.from_numpy(time_400hz.copy()).float()
    des_tensor = torch.from_numpy(des_dof_400hz.copy()).float()
    dof_tensor = torch.from_numpy(dof_pos_400hz.copy()).float()

    # Validate no NaN
    assert not torch.isnan(time_tensor).any(), "NaN in time tensor"
    assert not torch.isnan(des_tensor).any(), "NaN in des_dof_pos tensor"
    assert not torch.isnan(dof_tensor).any(), "NaN in dof_pos tensor"

    # Build enriched metadata (all values must be Python-native for torch.save)
    conversion_metadata = {
        "conversion_script": "convert_native_to_pace.py",
        "native_csv": os.path.basename(native_csv),
        "native_rows": int(len(df)),
        "native_time_range_s": [float(t_start), float(t_end)],
        "native_effective_tick_rate_hz": float(len(time_native) / max(t_end - t_start, 1e-6)),
        "command_update_count": int(n_cmd_updates),
        "command_effective_rate_hz": float(n_cmd_updates / max(t_end - t_start, 1e-6)),
        "target_rate_hz": float(target_rate_hz),
        "output_steps": int(n_steps),
        "target_resampling_method": "zero_order_hold_from_actual_held_target",
        "feedback_resampling_method": "linear_interpolation",
        "des_dof_pos_source": "actual_C++_held_target_via_SetJointCommand_NOT_theoretical_chirp",
        "joint_order": "pace_isaac_order_type_grouped",
        "joint_order_list": [str(n) for n in PACE_JOINT_ORDER],
        "shape_time": [int(s) for s in time_tensor.shape],
        "shape_des_dof_pos": [int(s) for s in des_tensor.shape],
        "shape_dof_pos": [int(s) for s in dof_tensor.shape],
        "original_metadata": metadata,
    }

    # Save
    save_dict = {
        "time": time_tensor,
        "des_dof_pos": des_tensor,
        "dof_pos": dof_tensor,
        "metadata": conversion_metadata,
    }

    torch.save(save_dict, output_pt)
    print(f"[INFO] Saved chirp_data.pt to: {output_pt}")
    print(f"[INFO]   time:         {list(time_tensor.shape)}")
    print(f"[INFO]   des_dof_pos:  {list(des_tensor.shape)}  (from actual C++ held targets, ZOH to {target_rate_hz}Hz)")
    print(f"[INFO]   dof_pos:      {list(dof_tensor.shape)}  (from actual C++ feedback, interp to {target_rate_hz}Hz)")
    print(f"[INFO]   metadata:     conversion provenance + original metadata")

    # Print summary stats
    print(f"\n[INFO] --- des_dof_pos range per joint (PACE order) ---")
    for pi in range(12):
        print(f"  {pi:2d} {PACE_JOINT_ORDER[pi]:16s}: "
              f"[{des_tensor[:, pi].min():.4f}, {des_tensor[:, pi].max():.4f}] rad")

    print(f"\n[INFO] --- dof_pos range per joint (PACE order) ---")
    for pi in range(12):
        print(f"  {pi:2d} {PACE_JOINT_ORDER[pi]:16s}: "
              f"[{dof_tensor[:, pi].min():.4f}, {dof_tensor[:, pi].max():.4f}] rad")

    # Check data integrity
    tracking_errors = (dof_tensor - des_tensor).abs()
    print(f"\n[INFO] --- Tracking error |dof - des| (PACE order) ---")
    print(f"  Mean: {tracking_errors.mean():.4f} rad")
    print(f"  Max:  {tracking_errors.max():.4f} rad")
    for pi in range(12):
        print(f"  {pi:2d} {PACE_JOINT_ORDER[pi]:16s}: "
              f"mean_err={tracking_errors[:, pi].mean():.4f} "
              f"max_err={tracking_errors[:, pi].max():.4f} rad")

    return save_dict


# ==========================================================================
#  CLI
# ==========================================================================

def main():
    parser = argparse.ArgumentParser(
        description="Convert PACEChirpCollectState native log to PACE chirp_data.pt"
    )
    parser.add_argument(
        "log_dir",
        help="Path to log directory containing native_log.csv and metadata.json",
    )
    parser.add_argument(
        "--target-rate", type=float, default=400.0,
        help="Target sample rate for PACE data in Hz (default: 400)",
    )
    parser.add_argument(
        "--output", type=str, default=None,
        help="Output path for chirp_data.pt (default: <log_dir>/chirp_data.pt)",
    )

    args = parser.parse_args()

    log_dir = Path(args.log_dir)
    if not log_dir.is_dir():
        print(f"ERROR: Directory not found: {log_dir}")
        sys.exit(1)

    native_csv = log_dir / "native_log.csv"
    metadata_json = log_dir / "metadata.json"

    if not native_csv.exists():
        print(f"ERROR: native_log.csv not found in {log_dir}")
        sys.exit(1)
    if not metadata_json.exists():
        print(f"ERROR: metadata.json not found in {log_dir}")
        sys.exit(1)

    # Determine output path
    if args.output:
        output_pt = args.output
    else:
        # Auto-path: read kp from metadata, save to pace-sim2real/data/mydog/kp_<kp>/
        with open(metadata_json) as f:
            meta = json.load(f)
        kp_vals = meta.get("kp_values", [])
        if kp_vals:
            kp_avg = int(round(sum(kp_vals) / len(kp_vals)))
        else:
            kp_avg = 0

        # Find PACE project root (look for .project-root marker, or use ~/pace-sim2real)
        pace_root = None
        for candidate in [
            os.path.expanduser("~/pace-sim2real"),
            str(Path(__file__).resolve().parents[3] / "pace-sim2real"),
        ]:
            if os.path.isdir(candidate):
                pace_root = Path(candidate)
                break
        if pace_root is None:
            print("ERROR: Cannot find pace-sim2real project root. Use --output to specify path.")
            sys.exit(1)

        kp_dir = pace_root / "data" / "mydog" / f"kp_{kp_avg}"
        kp_dir.mkdir(parents=True, exist_ok=True)
        output_pt = str(kp_dir / "chirp_data.pt")
        print(f"[INFO] Auto-detected: kp_avg={kp_avg}, pace_root={pace_root}")
        print(f"[INFO] Output: {output_pt}")

    print("=" * 60)
    print("  PACE Native Log → chirp_data.pt Converter")
    print("=" * 60)
    print(f"  Input CSV:  {native_csv}")
    print(f"  Input JSON: {metadata_json}")
    print(f"  Output PT:  {output_pt}")
    print(f"  Target rate: {args.target_rate} Hz")
    print("=" * 60)

    convert(
        native_csv=str(native_csv),
        metadata_json=str(metadata_json),
        output_pt=output_pt,
        target_rate_hz=args.target_rate,
    )

    print("\n[DONE] Conversion complete.")
    print(f"  → {output_pt} is ready for PACE fit.py")


if __name__ == "__main__":
    main()
