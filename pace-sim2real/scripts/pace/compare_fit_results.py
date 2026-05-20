#!/usr/bin/env python3
"""compare_fit_results.py — Compare PACE fit with/without encoder_bias."""

import torch, os, sys, json
from pathlib import Path
from typing import Optional

PACE_JOINT_NAMES = [
    "FL_HipX","FR_HipX","HL_HipX","HR_HipX",
    "FL_HipY","FR_HipY","HL_HipY","HR_HipY",
    "FL_Knee","FR_Knee","HL_Knee","HR_Knee",
]

def load_best_params(log_dir: str) -> Optional[dict]:
    """Load best parameters from a PACE log directory."""
    log_path = Path(log_dir)
    if not log_path.is_dir():
        print(f"  [WARN] {log_dir} not found")
        return None

    # Load the latest mean checkpoint
    mean_files = sorted(log_path.glob("mean_*.pt"))
    if not mean_files:
        print(f"  [WARN] no mean_*.pt in {log_dir}")
        return None

    mean = torch.load(mean_files[-1])

    # Load config to get bounds and fit_encoder_bias flag
    config = torch.load(log_path / "config.pt", weights_only=False)
    bounds = config["bounds"]
    fit_bias = config.get("fit_encoder_bias", True)

    num_joints = len(config["joint_order"])
    result = {
        "log_dir": str(log_path),
        "fit_encoder_bias": fit_bias,
        "num_params": mean.shape[0],
        "joint_order": config["joint_order"],
    }

    # Parse param slices based on whether bias was fitted
    if fit_bias:
        result["armature"]  = mean[0:12].tolist()
        result["viscous"]   = mean[12:24].tolist()
        result["coulomb"]   = mean[24:36].tolist()
        result["bias"]      = mean[36:48].tolist()
        result["delay"]     = mean[48].item()
        bias_bounds = bounds[36:48]
    else:
        result["armature"]  = mean[0:12].tolist()
        result["viscous"]   = mean[12:24].tolist()
        result["coulomb"]   = mean[24:36].tolist()
        result["bias"]      = [0.0] * 12
        result["delay"]     = mean[36].item()
        # No bias bounds

    # Check which params hit bounds
    result["bounds_hit"] = {"armature": [], "viscous": [], "coulomb": [], "bias": [], "delay": False}

    # Armature bounds
    arm_lo, arm_hi = bounds[0, 0].item(), bounds[0, 1].item()
    for i, v in enumerate(result["armature"]):
        if abs(v - arm_lo) < 1e-4 or abs(v - arm_hi) < 1e-4:
            result["bounds_hit"]["armature"].append((i, v, arm_lo, arm_hi))

    # Viscous bounds
    vis_lo, vis_hi = bounds[12, 0].item(), bounds[12, 1].item()
    for i, v in enumerate(result["viscous"]):
        if abs(v - vis_lo) < 1e-4 or abs(v - vis_hi) < 1e-4:
            result["bounds_hit"]["viscous"].append((i, v, vis_lo, vis_hi))

    # Coulomb bounds
    cou_lo, cou_hi = bounds[24, 0].item(), bounds[24, 1].item()
    for i, v in enumerate(result["coulomb"]):
        if abs(v - cou_lo) < 1e-4 or abs(v - cou_hi) < 1e-4:
            result["bounds_hit"]["coulomb"].append((i, v, cou_lo, cou_hi))

    # Bias bounds
    if fit_bias:
        bias_lo, bias_hi = bounds[36, 0].item(), bounds[36, 1].item()
        for i, v in enumerate(result["bias"]):
            if abs(v - bias_lo) < 1e-4 or abs(v - bias_hi) < 1e-4:
                result["bounds_hit"]["bias"].append((i, v, bias_lo, bias_hi))

    # Delay bounds
    delay_lo, delay_hi = bounds[-1, 0].item(), bounds[-1, 1].item()
    if abs(result["delay"] - delay_lo) < 1e-4 or abs(result["delay"] - delay_hi) < 1e-4:
        result["bounds_hit"]["delay"] = True

    # Load best trajectory for RMSE
    best_traj = log_path / "best_trajectory.pt"
    if best_traj.exists():
        traj = torch.load(best_traj)
        result["best_traj"] = traj
        # Compute per-joint RMSE if we have data
        data_file = "/home/gu/pace-sim2real/data/mydog/kp_120/chirp_data.pt"
        if os.path.exists(data_file):
            d = torch.load(data_file, weights_only=False)
            real_pos = d['dof_pos']  # [T, 12]
            # Best trajectory might need trimming to match
            T = min(traj.shape[1], real_pos.shape[0])
            rmse = torch.sqrt(torch.mean((traj[:, :T, :] - real_pos[:T, :].unsqueeze(0))**2, dim=1))
            result["rmse_per_joint"] = rmse[0].tolist()  # best candidate
            result["rmse_mean"] = rmse.mean().item()
            result["rmse_best"] = rmse[0].mean().item()
    else:
        # Compute RMSE from score (if available)
        scores = config.get("scores", None)
        if scores is not None:
            result["rmse_mean"] = torch.sqrt(torch.min(scores)).item()

    return result


def print_comparison(r1: dict, r2: dict, label1: str, label2: str):
    """Print side-by-side comparison of two fit results."""
    print(f"\n{'='*80}")
    print(f"  {label1:35s}  vs  {label2}")
    print(f"{'='*80}")

    # Per-joint parameter comparison
    for param_name, idx_range in [("Armature", range(12)), ("Viscous", range(12)),
                                   ("Coulomb", range(12)), ("Bias", range(12))]:
        print(f"\n  {param_name}:")
        print(f"  {'joint':<16s} {'with_bias':>10s} {'no_bias':>10s} {'diff':>10s}")
        print(f"  {'-'*48}")
        for pi in idx_range:
            v1 = r1.get(param_name.lower(), [0]*12)[pi] if r1 else 0
            v2 = r2.get(param_name.lower(), [0]*12)[pi] if r2 else 0
            print(f"  {PACE_JOINT_NAMES[pi]:<16s} {v1:10.4f} {v2:10.4f} {v1-v2:10.4f}")

    # Delay
    if r1 and r2:
        print(f"\n  Delay: with_bias={r1['delay']:.3f}  no_bias={r2['delay']:.3f}")

    # RMSE
    if r1 and r2 and "rmse_per_joint" in r1 and "rmse_per_joint" in r2:
        print(f"\n  Per-joint RMSE:")
        print(f"  {'joint':<16s} {'with_bias':>10s} {'no_bias':>10s} {'diff':>10s}")
        print(f"  {'-'*48}")
        for pi in range(12):
            v1 = r1["rmse_per_joint"][pi]
            v2 = r2["rmse_per_joint"][pi]
            print(f"  {PACE_JOINT_NAMES[pi]:<16s} {v1:10.4f} {v2:10.4f} {v1-v2:10.4f}")

    # Bounds hit count
    if r1 and r2:
        for param_name in ["armature", "viscous", "coulomb", "bias"]:
            n1 = len(r1["bounds_hit"][param_name])
            n2 = len(r2["bounds_hit"][param_name])
            print(f"  {param_name} bounds hit: with_bias={n1}, no_bias={n2}")


def main():
    if len(sys.argv) < 3:
        print("Usage: python compare_fit_results.py <with_bias_log_dir> <no_bias_log_dir>")
        print("Example:")
        print("  python compare_fit_results.py logs/pace/mydog/YY_MM_DD_HH-MM-SS/ logs/pace/mydog/YY_MM_DD_HH-MM-SS/")
        sys.exit(1)

    r_with = load_best_params(sys.argv[1])
    r_no   = load_best_params(sys.argv[2])

    if r_with is None and r_no is None:
        print("ERROR: Neither log directory found.")
        sys.exit(1)

    print_comparison(r_with, r_no, "With encoder_bias", "No encoder_bias")

    # Summary
    if r_with and r_no:
        print(f"\n{'='*80}")
        print(f"  SUMMARY")
        print(f"{'='*80}")
        total_bounds_with = sum(len(r_with["bounds_hit"][k]) for k in ["armature","viscous","coulomb","bias"])
        total_bounds_no   = sum(len(r_no["bounds_hit"][k])  for k in ["armature","viscous","coulomb","bias"])
        print(f"  Total params hitting bounds: with_bias={total_bounds_with}, no_bias={total_bounds_no}")
        if "rmse_best" in r_with and "rmse_best" in r_no:
            print(f"  RMSE: with_bias={r_with['rmse_best']:.4f}, no_bias={r_no['rmse_best']:.4f}")


if __name__ == "__main__":
    main()
