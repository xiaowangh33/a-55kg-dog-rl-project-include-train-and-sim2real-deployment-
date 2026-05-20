#!/usr/bin/env python3
"""
inject_pace_params.py — Inject PACE-fitted actuator params into mydog training config.

Reads PACE best fit results, maps PACE order → URDF per-joint dicts,
and prints the updated actuator config block.

Usage:
    python scripts/pace/inject_pace_params.py <pace_log_dir>

Output: Python code snippet to replace the actuators block in deeprobotics.py.
"""

import sys, torch
from pathlib import Path

# PACE type-grouped order (MYDOG_JOINT_ORDER)
PACE_JOINT_NAMES = [
    "FL_HipX_joint", "FR_HipX_joint", "HL_HipX_joint", "HR_HipX_joint",
    "FL_HipY_joint", "FR_HipY_joint", "HL_HipY_joint", "HR_HipY_joint",
    "FL_Knee_joint", "FR_Knee_joint", "HL_Knee_joint", "HR_Knee_joint",
]

# URDF/deployment order (per-leg)
URDF_JOINT_NAMES = [
    "FL_HipX_joint", "FL_HipY_joint", "FL_Knee_joint",
    "FR_HipX_joint", "FR_HipY_joint", "FR_Knee_joint",
    "HL_HipX_joint", "HL_HipY_joint", "HL_Knee_joint",
    "HR_HipX_joint", "HR_HipY_joint", "HR_Knee_joint",
]

# PACE → URDF mapping
pace_to_urdf = [URDF_JOINT_NAMES.index(n) for n in PACE_JOINT_NAMES]

# Actuator groups
HIPX_JOINTS = [n for n in URDF_JOINT_NAMES if "HipX" in n]   # FL, FR, HL, HR
HIPY_JOINTS = [n for n in URDF_JOINT_NAMES if "HipY" in n]
KNEE_JOINTS = [n for n in URDF_JOINT_NAMES if "Knee" in n]

# PACE parameter indices (37-param, no-bias fit)
# 0-11: armature, 12-23: viscous, 24-35: coulomb/friction, 36: delay
ARM_IDX   = slice(0, 12)
VIS_IDX   = slice(12, 24)
COU_IDX   = slice(24, 36)


def load_pace_params(log_dir: str) -> dict:
    """Load best fit params from PACE log directory."""
    p = Path(log_dir)
    if not p.is_dir():
        raise FileNotFoundError(f"Directory not found: {log_dir}")

    config = torch.load(p / "config.pt", weights_only=False)
    fit_bias = config.get("fit_encoder_bias", True)

    mean_files = sorted(p.glob("mean_*.pt"))
    if not mean_files:
        raise FileNotFoundError(f"No mean_*.pt found in {log_dir}")
    mean = torch.load(mean_files[-1])
    bounds = config["bounds"]

    result = {
        "fit_encoder_bias": fit_bias,
        "num_params": mean.shape[0],
    }

    if fit_bias:
        # 49 params
        result["armature"]  = mean[0:12].tolist()
        result["viscous"]   = mean[12:24].tolist()
        result["coulomb"]   = mean[24:36].tolist()
        result["bias"]      = mean[36:48].tolist()
        result["delay_raw"] = mean[48].item()
        result["delay_steps"] = int(round(mean[48].item()))
        bias_lo, bias_hi = bounds[36, 0].item(), bounds[36, 1].item()
    else:
        # 37 params
        result["armature"]  = mean[0:12].tolist()
        result["viscous"]   = mean[12:24].tolist()
        result["coulomb"]   = mean[24:36].tolist()
        result["bias"]      = [0.0] * 12
        result["delay_raw"] = mean[36].item()
        result["delay_steps"] = int(round(mean[36].item()))
        bias_lo, bias_hi = 0.0, 0.0

    result["delay_sec"] = result["delay_raw"] * 0.0025  # 400Hz step

    # Check bounds hits
    for key, idx_range in [("armature", range(12)), ("viscous", range(12)),
                            ("coulomb", range(12))]:
        vals = result[key]
        lo = bounds[idx_range[0], 0].item()
        hi = bounds[idx_range[0], 1].item()
        hits = [(i, vals[i]) for i in range(len(vals)) if abs(vals[i] - lo) < 1e-4 or abs(vals[i] - hi) < 1e-4]
        if hits:
            print(f"  [WARN] {key} bounds hit ({lo}-{hi}): {hits}")
    if not result["fit_encoder_bias"]:
        print(f"  [INFO] encoder_bias fixed at 0.0 (NOT optimized)")

    return result


def build_per_joint_dict(pace_values: list, actuator_joint_names: list) -> dict:
    """Convert PACE-order values to a dict keyed by actuator joint names."""
    result = {}
    for jn in actuator_joint_names:
        pace_idx = PACE_JOINT_NAMES.index(jn)
        result[jn] = pace_values[pace_idx]
    return result


def main():
    if len(sys.argv) < 2:
        print("Usage: python inject_pace_params.py <pace_log_dir>")
        sys.exit(1)

    params = load_pace_params(sys.argv[1])

    # Build per-joint dicts
    armature_hipx  = build_per_joint_dict(params["armature"], HIPX_JOINTS)
    armature_hipy  = build_per_joint_dict(params["armature"], HIPY_JOINTS)
    armature_knee  = build_per_joint_dict(params["armature"], KNEE_JOINTS)

    viscous_hipx   = build_per_joint_dict(params["viscous"],  HIPX_JOINTS)
    viscous_hipy   = build_per_joint_dict(params["viscous"],  HIPY_JOINTS)
    viscous_knee   = build_per_joint_dict(params["viscous"],  KNEE_JOINTS)

    coulomb_hipx   = build_per_joint_dict(params["coulomb"],  HIPX_JOINTS)
    coulomb_hipy   = build_per_joint_dict(params["coulomb"],  HIPY_JOINTS)
    coulomb_knee   = build_per_joint_dict(params["coulomb"],  KNEE_JOINTS)

    bias_hipx      = build_per_joint_dict(params["bias"],     HIPX_JOINTS)
    bias_hipy      = build_per_joint_dict(params["bias"],     HIPY_JOINTS)
    bias_knee      = build_per_joint_dict(params["bias"],     KNEE_JOINTS)

    delay = params["delay_steps"]

    # Print parameter summary
    print(f"Source: {sys.argv[1]}")
    print(f"fit_encoder_bias: {params['fit_encoder_bias']}")
    print(f"delay: {delay} steps @ 400Hz = {delay * 0.0025*1000:.1f} ms")
    print()

    print("=== Parameter Summary (PACE order) ===")
    print(f"{'idx':>3s} {'joint':<16s} {'armature':>12s} {'viscous':>10s} {'coulomb':>10s} {'bias':>10s}")
    print("-" * 65)
    for pi in range(12):
        print(f"{pi:3d} {PACE_JOINT_NAMES[pi]:<16s} {params['armature'][pi]:12.6f} "
              f"{params['viscous'][pi]:10.4f} {params['coulomb'][pi]:10.4f} {params['bias'][pi]:10.4f}")

    # Print the config block for deeprobotics.py
    print("\n# ── Copy this into DEEPROBOTICS_Mydog_CFG.actuators in deeprobotics.py ──")
    print(f'''
    actuators={{
        "Hip": DelayedPDActuatorCfg(
            joint_names_expr=[".*_HipX_joint"],
            effort_limit=84.0,
            velocity_limit=17.0,
            stiffness=200.0,
            damping=5.0,
            armature={armature_hipx},
            friction={coulomb_hipx},
            viscous_friction={viscous_hipx},
            min_delay=0,
            max_delay={delay},
        ),
        "Thigh": DelayedPDActuatorCfg(
            joint_names_expr=[".*_HipY_joint"],
            effort_limit=84.0,
            velocity_limit=17.0,
            stiffness=200.0,
            damping=5.0,
            armature={armature_hipy},
            friction={coulomb_hipy},
            viscous_friction={viscous_hipy},
            min_delay=0,
            max_delay={delay},
        ),
        "Calf": DelayedPDActuatorCfg(
            joint_names_expr=[".*_Knee_joint"],
            effort_limit=180.0,
            velocity_limit=18.0,
            stiffness=200.0,
            damping=5.0,
            armature={armature_knee},
            friction={coulomb_knee},
            viscous_friction={viscous_knee},
            min_delay=0,
            max_delay={delay},
        ),
    }},
''')

    # Note about encoder_bias
    if params["fit_encoder_bias"]:
        print("# NOTE: encoder_bias was fitted:")
        for pi in range(12):
            print(f"#   {PACE_JOINT_NAMES[pi]}: {params['bias'][pi]:.4f}")
        print("# DelayedPDActuatorCfg does NOT support encoder_bias.")
        print("# To use bias, switch to PaceDCMotorCfg (from pace_sim2real.utils).")
    else:
        print("# Encoder bias: fixed at 0.0 (not fitted). URDF zero = calibration anchor.")


if __name__ == "__main__":
    main()
