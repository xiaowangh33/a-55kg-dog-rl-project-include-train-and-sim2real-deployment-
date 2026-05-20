#!/usr/bin/env python3
"""
PACE Chirp Data Collection for MyDog Robot
==========================================
Injects chirp position targets through the EXACT same SetJointCommand pipeline
as RL policy inference, using shared memory to interface with the running deployment.

Pipeline (identical to RL):
  Python SHM write → IdleState::Run() reads SHM → SetJointCommand(res)
  → position safety clip → cached pos_cmd_ → ApplyTorqueCommands (1kHz PD+gc+friction+safety)
  → EtherCAT PDO → motor

Usage:
  # Dry-run (no hardware needed, just print what would happen)
  python scripts/pace_chirp_collect.py --dry-run

  # Real robot collection (robot must be in Idle state, motors enabled)
  python scripts/pace_chirp_collect.py --enable-real-run --kp 80 --kd 2.0

  # Custom chirp parameters
  python scripts/pace_chirp_collect.py --enable-real-run --kp 200 --kd 3.0 \
      --duration 25 --freq-min 0.1 --freq-max 2.0 \
      --amp-hipx 0.08 --amp-hipy 0.12 --amp-knee 0.20

Author: PACE integration for MyDog
"""

import argparse
import ctypes
import mmap
import os
import sys
import time
import struct
import json
from pathlib import Path
from datetime import datetime

import numpy as np

# ============================================================================
# Shared memory structures (must match C++ definitions exactly)
# ============================================================================
DOF_COUNT = 12

class ShmJointCmd(ctypes.Structure):
    _fields_ = [
        ("kp", ctypes.c_float),
        ("goal_joint_pos", ctypes.c_float),
        ("kd", ctypes.c_float),
        ("goal_joint_vel", ctypes.c_float),
        ("torque_feedforward", ctypes.c_float),
    ]

class ShmRobotData(ctypes.Structure):
    _fields_ = [
        ("JointPosition", ctypes.c_float * DOF_COUNT),
        ("JointVelocity", ctypes.c_float * DOF_COUNT),
        ("JointTorque", ctypes.c_float * DOF_COUNT),
        ("ImuRpy", ctypes.c_float * 3),
        ("ImuAcc", ctypes.c_float * 3),
        ("ImuOmega", ctypes.c_float * 3),
    ]

class ShmRobotDataAll(ctypes.Structure):
    _fields_ = [
        ("robot_data", ShmRobotData),
        ("joint_cmd", ShmJointCmd * DOF_COUNT),
        ("kp_base", ctypes.c_float * 3),
        ("kd_base", ctypes.c_float * 3),
        ("front_leg_kp_scale", ctypes.c_float),
        ("back_leg_kp_scale", ctypes.c_float),
        ("front_leg_kd_scale", ctypes.c_float),
        ("back_leg_kd_scale", ctypes.c_float),
    ]

class MOTOR_DATA(ctypes.Structure):
    _fields_ = [
        ("status_word", ctypes.c_uint16),
        ("actual_position", ctypes.c_int32),
        ("actual_torque", ctypes.c_int16),
        ("mode_display", ctypes.c_int8),
        ("control_word", ctypes.c_uint16),
        ("mode_of_operation", ctypes.c_int8),
        ("target_torque", ctypes.c_int16),
        ("cia402_state", ctypes.c_uint8),
        ("enabled", ctypes.c_uint8),
        ("fault", ctypes.c_uint8),
    ]

class SOEM_MOTOR_DATA(ctypes.Structure):
    _fields_ = [
        ("motor_data", MOTOR_DATA * DOF_COUNT),
    ]

# ============================================================================
# Robot metadata (mirrors Mydog_integrated_hardware_interface.hpp)
# ============================================================================

# Deployment joint order (C++ robot_order, used in SHM)
DEPLOY_JOINT_ORDER = [
    "FL_HipX_joint", "FL_HipY_joint", "FL_Knee_joint",
    "FR_HipX_joint", "FR_HipY_joint", "FR_Knee_joint",
    "HL_HipX_joint", "HL_HipY_joint", "HL_Knee_joint",
    "HR_HipX_joint", "HR_HipY_joint", "HR_Knee_joint",
]

# Isaac training order (grouped by joint type → what PACE expects)
ISAAC_JOINT_ORDER = [
    "FL_HipX_joint", "FR_HipX_joint", "HL_HipX_joint", "HR_HipX_joint",
    "FL_HipY_joint", "FR_HipY_joint", "HL_HipY_joint", "HR_HipY_joint",
    "FL_Knee_joint", "FR_Knee_joint", "HL_Knee_joint", "HR_Knee_joint",
]

# EtherCAT slave mapping: joint_index → slave_number
SLAVE_MAP = [1, 2, 3, 12, 11, 10, 6, 5, 4, 8, 9, 7]

# URDF joint limits (rad) — used to compute des_dof_pos as post-clamp target
URDF_JOINT_LOWER_RAD = [
    -1.178, -3.21, 0.0,   # FL: HipX, HipY, Knee
    -1.178, -2.67, 0.0,   # FR
    -1.178, -3.21, 0.0,   # HL
    -1.178, -2.67, 0.0,   # HR
]
URDF_JOINT_UPPER_RAD = [
    1.178, 0.96, 2.1,
    1.178, 1.51, 2.1,
    1.178, 0.96, 2.1,
    1.178, 1.51, 2.1,
]
URDF_ZERO_OFFSET_RAD = [0.0] * 12

# Build deploy→Isaac index permutation
DEPLOY_TO_ISAAC_IDX = [ISAAC_JOINT_ORDER.index(name) for name in DEPLOY_JOINT_ORDER]


def clamp_positions(joint_pos_deploy_order):
    """Apply the same URDF clamp as SetJointCommand."""
    clamped = np.zeros(12, dtype=np.float64)
    for i in range(12):
        q_urdf = joint_pos_deploy_order[i] + URDF_ZERO_OFFSET_RAD[i]
        q_clamped = np.clip(q_urdf, URDF_JOINT_LOWER_RAD[i], URDF_JOINT_UPPER_RAD[i])
        clamped[i] = q_clamped - URDF_ZERO_OFFSET_RAD[i]
    return clamped


# ============================================================================
# Shared memory interface
# ============================================================================

def find_shm_path(pattern):
    """Find a shared memory file in /dev/shm matching pattern."""
    candidates = []
    for name in os.listdir("/dev/shm"):
        if pattern.lower() in name.lower():
            candidates.append(os.path.join("/dev/shm", name))
    return candidates


class ShmInterface:
    """Interface to robot shared memory via POSIX shm."""

    def __init__(self, workspace="quardLeg"):
        self.workspace = workspace
        self.robot_state_fd = None
        self.soem_fd = None
        self.robot_state_buf = None
        self.soem_buf = None
        self.robot_state = None
        self.soem_data = None

    def connect(self):
        """Find and map shared memory segments."""
        # Find robot state SHM
        robot_candidates = find_shm_path(f"{self.workspace}_ShmRobotDataAll")
        if not robot_candidates:
            robot_candidates = find_shm_path("robot_state")
        if not robot_candidates:
            # Try broader search
            robot_candidates = find_shm_path(self.workspace)
            # Filter to likely robot state (larger, not SOEM)
            robot_candidates = [c for c in robot_candidates if "SOEM" not in c and "motor" not in c.lower()]

        if robot_candidates:
            shm_path = robot_candidates[0]
            shm_size = ctypes.sizeof(ShmRobotDataAll)
            self.robot_state_fd = os.open(shm_path, os.O_RDWR)
            self.robot_state_buf = mmap.mmap(
                self.robot_state_fd, shm_size,
                mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE
            )
            self.robot_state = ShmRobotDataAll.from_buffer(self.robot_state_buf)
            print(f"[SHM] Robot state connected: {shm_path} ({shm_size} bytes)")
        else:
            print("[SHM] WARNING: Robot state SHM not found in /dev/shm")

        # Find SOEM motor data SHM
        soem_candidates = find_shm_path("SOEM")
        if not soem_candidates:
            soem_candidates = find_shm_path("motor_data")

        if soem_candidates:
            shm_path = soem_candidates[0]
            shm_size = ctypes.sizeof(SOEM_MOTOR_DATA)
            self.soem_fd = os.open(shm_path, os.O_RDWR)
            self.soem_buf = mmap.mmap(
                self.soem_fd, shm_size,
                mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE
            )
            self.soem_data = SOEM_MOTOR_DATA.from_buffer(self.soem_buf)
            print(f"[SHM] SOEM motor data connected: {shm_path} ({shm_size} bytes)")
        else:
            print("[SHM] WARNING: SOEM motor data SHM not found in /dev/shm")

        return self.robot_state is not None

    def write_joint_command(self, joint_idx, kp, goal_pos, kd=0.0, goal_vel=0.0, tau_ff=0.0):
        """Write a joint command to SHM (deployment order)."""
        if self.robot_state is None:
            return
        cmd = self.robot_state.joint_cmd[joint_idx]
        cmd.kp = float(kp)
        cmd.goal_joint_pos = float(goal_pos)
        cmd.kd = float(kd)
        cmd.goal_joint_vel = float(goal_vel)
        cmd.torque_feedforward = float(tau_ff)

    def write_kp_scale(self, front_kp=1.0, back_kp=1.0, front_kd=1.0, back_kd=1.0):
        """Write kp/kd leg scaling factors."""
        if self.robot_state is None:
            return
        self.robot_state.front_leg_kp_scale = float(front_kp)
        self.robot_state.back_leg_kp_scale = float(back_kp)
        self.robot_state.front_leg_kd_scale = float(front_kd)
        self.robot_state.back_leg_kd_scale = float(back_kd)

    def read_joint_positions(self):
        """Read actual encoder joint positions from SHM (deployment order). Returns float32[12]."""
        if self.robot_state is None:
            return np.zeros(12, dtype=np.float64)
        return np.array([self.robot_state.robot_data.JointPosition[i] for i in range(12)],
                        dtype=np.float64)

    def read_joint_velocities(self):
        """Read actual joint velocities from SHM (deployment order)."""
        if self.robot_state is None:
            return np.zeros(12, dtype=np.float64)
        return np.array([self.robot_state.robot_data.JointVelocity[i] for i in range(12)],
                        dtype=np.float64)

    def read_joint_torques(self):
        """Read actual joint torques from SHM (deployment order)."""
        if self.robot_state is None:
            return np.zeros(12, dtype=np.float64)
        return np.array([self.robot_state.robot_data.JointTorque[i] for i in range(12)],
                        dtype=np.float64)

    def read_motor_states(self):
        """Read motor enabled/fault states from SOEM SHM."""
        if self.soem_data is None:
            return None
        states = []
        for i in range(DOF_COUNT):
            m = self.soem_data.motor_data[i]
            states.append({
                "slave": i + 1,
                "cia402_state": m.cia402_state,
                "enabled": m.enabled,
                "fault": m.fault,
                "actual_position_counts": m.actual_position,
                "target_torque_raw": m.target_torque,
                "actual_torque_raw": m.actual_torque,
            })
        return states

    def close(self):
        if self.robot_state_buf:
            self.robot_state_buf.close()
        if self.robot_state_fd:
            os.close(self.robot_state_fd)
        if self.soem_buf:
            self.soem_buf.close()
        if self.soem_fd:
            os.close(self.soem_fd)


# ============================================================================
# Chirp signal generation
# ============================================================================

def generate_chirp(duration, dt, f0, f1, amplitudes_deploy_order):
    """
    Generate chirp position targets (deployment joint order).

    Returns:
        time: np.array [T]
        chirp: np.array [T, 12] in deployment order
    """
    num_steps = int(duration / dt)
    t = np.linspace(0, duration, num_steps)
    # Linear chirp: phase = 2*pi*(f0*t + (f1-f0)/(2*D)*t^2)
    phase = 2 * np.pi * (f0 * t + ((f1 - f0) / (2 * duration)) * t ** 2)
    chirp_wave = np.sin(phase)  # [T]

    chirp = np.zeros((num_steps, 12), dtype=np.float64)
    for i in range(12):
        chirp[:, i] = chirp_wave * amplitudes_deploy_order[i]

    return t, chirp


# ============================================================================
# Main collection routine
# ============================================================================

def run_collection(args):
    """Main chirp data collection routine."""
    # --- Safety preamble ---
    print("=" * 70)
    print("  PACE Chirp Data Collection — MyDog Robot")
    print("=" * 70)
    print()
    print("  ⚠️  WARNING ⚠️")
    print("  This script writes position commands to the robot's shared memory.")
    print("  If the robot is powered on and motors are enabled, it WILL move.")
    print()
    print("  PREREQUISITES:")
    print("  1. Robot MUST be securely suspended (legs hanging free)")
    print("  2. Deployment binary MUST be running (rl_deploy)")
    print("  3. Robot MUST be in Idle state")
    print("  4. Motors MUST be enabled")
    print("  5. Emergency stop MUST be accessible")
    print()
    print("  *** COMPENSATION MUST BE OFF (pure position-control ID) ***")
    print("  6. Gravity compensation:  DISABLED (GRAVITY_COMP_ENABLED must NOT be set)")
    print("  7. Friction compensation: DISABLED (FRICTION_COMP_ENABLED must NOT be set)")
    print("     → Both default to OFF in deployment code. If you previously set")
    print("       these env vars, unset them before restarting rl_deploy:")
    print("         unset GRAVITY_COMP_ENABLED")
    print("         unset FRICTION_COMP_ENABLED")
    print()

    if not args.enable_real_run:
        print("  [DRY-RUN MODE] No hardware access. Use --enable-real-run for real robot.")
        print()
        _run_dry_run(args)
        return

    # Real-run safety confirmation
    print("=" * 70)
    print("  REAL RUN MODE — SAFETY CONFIRMATION REQUIRED")
    print("=" * 70)
    print()
    print("  Confirm ALL of the following before proceeding:")
    print(f"   ☐ Robot is SECURELY SUSPENDED (all 4 legs hanging free)")
    print(f"   ☐ Motors are ENABLED and in OPERATION_ENABLED state")
    print(f"   ☐ Emergency stop is within reach")
    print(f"   ☐ Gravity compensation: OFF (GRAVITY_COMP_ENABLED NOT set)")
    print(f"   ☐ Friction compensation: OFF (FRICTION_COMP_ENABLED NOT set)")
    print(f"   ☐ Kp = {args.kp}, Kd = {args.kd}")
    print(f"   ☐ Chirp amplitudes: HipX={args.amp_hipx}, HipY={args.amp_hipy}, Knee={args.amp_knee} rad")
    print(f"   ☐ Frequency range: {args.freq_min}-{args.freq_max} Hz, Duration: {args.duration}s")
    print()

    if not args.yes:
        response = input("  Type 'YES' (all caps) to proceed: ")
        if response != "YES":
            print("  Aborted by user.")
            return

    # --- Connect to shared memory ---
    print("\n[1/6] Connecting to shared memory...")
    shm = ShmInterface(workspace=args.workspace)
    if not shm.connect():
        print("  ERROR: Could not connect to robot shared memory.")
        print("  Is rl_deploy running? Is the robot in Idle state?")
        print("  Available SHM files in /dev/shm:")
        for f in sorted(os.listdir("/dev/shm")):
            print(f"    /dev/shm/{f}")
        return

    # --- Verify compensation is OFF ---
    print("\n[2/7] Checking compensation state...")
    grav_env = os.environ.get("GRAVITY_COMP_ENABLED", "")
    fric_env = os.environ.get("FRICTION_COMP_ENABLED", "")
    if grav_env and grav_env != "0":
        print(f"  ⚠  GRAVITY_COMP_ENABLED={grav_env} is SET in this shell's environment!")
        print(f"     Gravity compensation will ADD extra torque → corrupts ID result.")
        print(f"     Run: unset GRAVITY_COMP_ENABLED && <restart rl_deploy>")
    else:
        print(f"  ✓  GRAVITY_COMP_ENABLED not set (gravity comp OFF)")
    if fric_env and fric_env != "0":
        print(f"  ⚠  FRICTION_COMP_ENABLED={fric_env} is SET in this shell's environment!")
        print(f"     Friction compensation will ADD extra torque → corrupts ID result.")
        print(f"     Run: unset FRICTION_COMP_ENABLED && <restart rl_deploy>")
    else:
        print(f"  ✓  FRICTION_COMP_ENABLED not set (friction comp OFF)")

    # NOTE: The C++ process may have been started from a different shell.
    # env vars checked above are only our shell. The user must verify the
    # deployment process itself was started without those vars.
    print(f"  ℹ  Confirm the rl_deploy process was also started WITHOUT these env vars.")
    print()

    # --- Check motor states ---
    print("[3/7] Checking motor states...")
    motor_states = shm.read_motor_states()
    if motor_states:
        enabled_count = sum(1 for m in motor_states if m["enabled"])
        fault_count = sum(1 for m in motor_states if m["fault"])
        print(f"  Motors enabled: {enabled_count}/12")
        print(f"  Motors in fault: {fault_count}/12")
        for i, m in enumerate(motor_states):
            state_name = {0: "N/A", 1: "INIT", 2: "SWITCH_ON_DISABLED",
                          3: "READY", 4: "OPERATION_ENABLED", 5: "FAULT"}.get(m["cia402_state"], "?")
            flag = "⚠" if not m["enabled"] or m["fault"] else "✓"
            print(f"    [{flag}] joint {i} ({DEPLOY_JOINT_ORDER[i]}): "
                  f"slave={m['slave']}, state={state_name}, fault={m['fault']}")

        if enabled_count < 12:
            print(f"\n  WARNING: Only {enabled_count}/12 motors enabled!")
            if not args.force:
                print("  Use --force to proceed anyway, or enable all motors first.")
                shm.close()
                return
        if fault_count > 0:
            print(f"\n  WARNING: {fault_count} motors in fault state!")
            if not args.force:
                print("  Use --force to proceed anyway, or clear faults first.")
                shm.close()
                return
    else:
        print("  WARNING: Could not read motor states from SOEM SHM.")
        print("  Cannot verify motors are enabled. Proceeding anyway...")

    # --- Read initial positions ---
    print("\n[4/7] Reading initial joint positions...")
    initial_pos = shm.read_joint_positions()
    print(f"  Initial positions (deployment order, rad):")
    for i in range(12):
        print(f"    [{i}] {DEPLOY_JOINT_ORDER[i]}: {initial_pos[i]:.4f}")

    # --- Set kp/kd scaling to 1.0 (we control kp directly) ---
    shm.write_kp_scale(1.0, 1.0, 1.0, 1.0)

    # --- Generate chirp signal ---
    print(f"\n[5/7] Generating chirp signal...")
    control_dt = args.control_dt  # deploy control dt (matches state machine ~50Hz or custom)
    # Actually, the state machine runs at ~50Hz, and the SHM read happens at that rate.
    # We need to write at a rate that matches or exceeds the state machine rate.
    # For data recording, we sample at control frequency and generate accordingly.

    # Chirp amplitudes in deployment order
    # Deployment order: FL(HipX,HipY,Knee), FR(HipX,HipY,Knee), HL(HipX,HipY,Knee), HR(HipX,HipY,Knee)
    amps_deploy = np.array([
        args.amp_hipx, args.amp_hipy, args.amp_knee,   # FL
        args.amp_hipx, args.amp_hipy, args.amp_knee,   # FR
        args.amp_hipx, args.amp_hipy, args.amp_knee,   # HL
        args.amp_hipx, args.amp_hipy, args.amp_knee,   # HR
    ], dtype=np.float64)

    time_arr, chirp_arr = generate_chirp(
        duration=args.duration,
        dt=control_dt,
        f0=args.freq_min,
        f1=args.freq_max,
        amplitudes_deploy_order=amps_deploy,
    )

    # Add DC bias: chirp oscillates around initial position
    chirp_arr += initial_pos[np.newaxis, :]

    num_steps = len(time_arr)
    print(f"  Steps: {num_steps}, Duration: {time_arr[-1]:.1f}s, dt={control_dt:.4f}s")

    # --- Verify chirp stays within URDF limits ---
    max_violations = 0
    for i in range(12):
        q_urdf = chirp_arr[:, i] + URDF_ZERO_OFFSET_RAD[i]
        below = np.sum(q_urdf < URDF_JOINT_LOWER_RAD[i])
        above = np.sum(q_urdf > URDF_JOINT_UPPER_RAD[i])
        if below + above > 0:
            print(f"  WARNING: {DEPLOY_JOINT_ORDER[i]}: {below} below, {above} above URDF limits!")
            max_violations = max(max_violations, below + above)

    if max_violations > 0:
        print("  ERROR: Chirp exceeds URDF joint limits! Reduce amplitudes and retry.")
        shm.close()
        return

    print("  Chirp within URDF limits — OK.")

    # --- Run collection loop ---
    # Three independent clocks (all derived from PACE sim rate):
    #   1. command_update_frequency = 1/control_dt    (~20Hz, matches RL decimation)
    #   2. raw_read_frequency       = 1/read_dt       (~200Hz, encoder sampling)
    #   3. pace_sim_frequency       = 1/pace_sim_dt   (400Hz, output after ZOH resample)
    #
    # Collection records:
    #   - command_update_times:  exact times when SHM writes happened
    #   - command_targets:       the target values written (deploy order, pre-clamp)
    #   - sample_times_raw:      exact times when encoder was read
    #   - dof_pos/dof_vel:       encoder readings at sample_times_raw
    #
    # Resample to 400Hz:
    #   - des_dof_pos: true ZOH via np.searchsorted on command_update_times
    #   - dof_pos:     linear interp via np.interp on sample_times_raw
    print(f"\n[6/7] Starting chirp data collection (~{args.duration}s, {num_steps} chirp steps)...")
    print("  Press Ctrl+C to abort.")

    pace_sim_dt = 0.0025       # PACE simulation dt (400Hz)
    read_dt = 0.005            # 200Hz encoder read interval

    # Dynamic lists (append as we go — don't pre-allocate)
    command_update_times = []   # timestamps of actual SHM writes
    command_targets = []        # [N_cmd, 12] target values written (deploy order)
    sample_times_raw = []       # timestamps of SHM reads
    dof_pos_list = []           # [N_read, 12] encoder pos at each read
    dof_vel_list = []           # [N_read, 12] encoder vel at each read

    # t=0: explicit first write BEFORE entering timed loop
    t0_target = chirp_arr[0, :].copy()
    t0_des = clamp_positions(t0_target)
    for i in range(12):
        shm.write_joint_command(i, kp=args.kp, goal_pos=float(t0_target[i]),
                                kd=args.kd, goal_vel=0.0, tau_ff=0.0)
    command_update_times.append(0.0)
    command_targets.append(t0_des)   # post-clamp = actual des_dof_pos sent to motor

    start_time = time.monotonic()
    next_write_time = control_dt     # next SHM write at t = control_dt, 2*control_dt, ...
    next_read_time = 0.0             # first read at t=0

    try:
        while True:
            now = time.monotonic()
            t_elapsed = now - start_time
            if t_elapsed >= args.duration:
                break

            # --- Scheduled SHM read ---
            if t_elapsed >= next_read_time:
                current_pos = shm.read_joint_positions()
                current_vel = shm.read_joint_velocities()
                sample_times_raw.append(t_elapsed)
                dof_pos_list.append(current_pos.copy())
                dof_vel_list.append(current_vel.copy())
                next_read_time += read_dt

                # Catch up if we fell behind (shouldn't happen at 200Hz on modern CPU)
                if next_read_time <= t_elapsed:
                    next_read_time = t_elapsed + read_dt

            # --- Scheduled SHM write (RL-equivalent rate) ---
            if t_elapsed >= next_write_time:
                chirp_idx = min(int(t_elapsed / control_dt), num_steps - 1)
                target = chirp_arr[chirp_idx, :].copy()
                des = clamp_positions(target)
                for i in range(12):
                    shm.write_joint_command(i, kp=args.kp, goal_pos=float(target[i]),
                                            kd=args.kd, goal_vel=0.0, tau_ff=0.0)
                command_update_times.append(t_elapsed)
                command_targets.append(des)   # post-clamp target
                next_write_time += control_dt
                if next_write_time <= t_elapsed:
                    next_write_time = t_elapsed + control_dt

            # Progress indicator
            n_reads = len(sample_times_raw)
            if n_reads % 1000 == 0 and n_reads > 0:
                progress = 100.0 * t_elapsed / args.duration
                print(f"  [{min(progress,100):5.1f}%] reads={n_reads}, cmds={len(command_update_times)}, "
                      f"elapsed={t_elapsed:.1f}s")

            # Short sleep to avoid busy-waiting at 100% CPU
            time.sleep(0.0002)  # 200μs

    except KeyboardInterrupt:
        print(f"\n  Interrupted. reads={len(sample_times_raw)}, cmds={len(command_update_times)}")
    finally:
        # Emergency: zero kp to go limp
        print("\n  Setting kp=0 (limp mode)...")
        for i in range(12):
            shm.write_joint_command(i, kp=0.0, goal_pos=float(initial_pos[i]), kd=0.0)
        time.sleep(0.1)

    # Convert lists to arrays
    sample_times_raw = np.array(sample_times_raw, dtype=np.float64)
    dof_pos_raw = np.array(dof_pos_list, dtype=np.float64)        # [N_read, 12]
    dof_vel_raw = np.array(dof_vel_list, dtype=np.float64)        # [N_read, 12]
    command_update_times = np.array(command_update_times, dtype=np.float64)  # [N_cmd]
    command_targets = np.array(command_targets, dtype=np.float64)            # [N_cmd, 12]

    duration_actual = sample_times_raw[-1] if len(sample_times_raw) > 0 else 0.0
    n_reads = len(sample_times_raw)
    n_cmds = len(command_update_times)
    print(f"  Raw collection: {n_reads} reads (~{n_reads/duration_actual:.0f}Hz), "
          f"{n_cmds} commands (~{n_cmds/duration_actual:.0f}Hz)")
    print(f"  Actual duration: {duration_actual:.3f}s")

    # =========================================================================
    # RESAMPLE to PACE simulation rate (400Hz)
    #
    #   PACE native: chirp generated at 400Hz, actions written at 400Hz,
    #   dof_pos/des_dof_pos both recorded at 400Hz — all driven by sim.dt.
    #
    #   Real robot: q_des updated at ~20Hz (ZOH between writes),
    #   encoder sampled at ~200Hz.
    #
    #   Resample to 400Hz grid aligned with PACE's sim.dt:
    #     - des_dof_pos: TRUE ZOH via np.searchsorted(command_update_times)
    #     - dof_pos:     linear interpolation via np.interp(sample_times_raw)
    # =========================================================================
    print("\n  Resampling to PACE simulation rate (400Hz)...")
    pace_dt = pace_sim_dt
    eps = pace_dt * 0.5  # small epsilon to ensure last point is included
    pace_time = np.arange(0.0, duration_actual + eps, pace_dt, dtype=np.float64)
    pace_steps = len(pace_time)

    dof_pos_400 = np.zeros((pace_steps, 12), dtype=np.float64)
    dof_vel_400 = np.zeros((pace_steps, 12), dtype=np.float64)
    des_dof_400 = np.zeros((pace_steps, 12), dtype=np.float64)

    # dof_pos / dof_vel: linear interpolation from raw samples
    if n_reads >= 2:
        for j in range(12):
            dof_pos_400[:, j] = np.interp(pace_time, sample_times_raw, dof_pos_raw[:, j])
            dof_vel_400[:, j] = np.interp(pace_time, sample_times_raw, dof_vel_raw[:, j])
    elif n_reads == 1:
        dof_pos_400[:, :] = dof_pos_raw[0, :]
        dof_vel_400[:, :] = dof_vel_raw[0, :]

    # des_dof_pos: TRUE ZOH using command_update_times
    # For each pace_time[i], find the most recent command that was already active
    idx = np.searchsorted(command_update_times, pace_time, side="right") - 1
    idx = np.clip(idx, 0, n_cmds - 1)
    des_dof_400 = command_targets[idx, :]  # [pace_steps, 12]

    # raw_chirp_pos: ZOH of pre-clamp target (for debugging filter/clip latency)
    # Use the same command_update_times, but with pre-clamp values from chirp_arr
    chirp_idx_at_cmd = np.clip(
        (command_update_times / control_dt).astype(np.int64), 0, num_steps - 1)
    raw_targets_at_cmd = chirp_arr[chirp_idx_at_cmd, :]  # [N_cmd, 12] pre-clamp
    raw_chirp_400 = raw_targets_at_cmd[idx, :]             # [pace_steps, 12] ZOH

    print(f"  Resampled: {pace_steps} steps at 400Hz (dt={pace_dt:.4f}s)")
    print(f"  des_dof_pos: true ZOH ({n_cmds} command steps → {pace_steps} output steps)")
    print(f"  dof_pos:     linear interp ({n_reads} raw reads → {pace_steps} output steps)")

    # Use 400Hz data for saving
    dof_pos_buffer = dof_pos_400
    dof_vel_buffer = dof_vel_400
    des_dof_pos_buffer = des_dof_400
    raw_chirp_pos_buffer = raw_chirp_400
    time_record_buffer = pace_time

    # --- Remap from deployment order → Isaac order for PACE ---
    print("\n[7/7] Remapping to Isaac order and saving...")
    dof_pos_isaac = dof_pos_buffer[:, DEPLOY_TO_ISAAC_IDX]
    dof_vel_isaac = dof_vel_buffer[:, DEPLOY_TO_ISAAC_IDX]
    des_dof_isaac = des_dof_pos_buffer[:, DEPLOY_TO_ISAAC_IDX]
    raw_chirp_isaac = raw_chirp_pos_buffer[:, DEPLOY_TO_ISAAC_IDX]

    # --- Save .pt file (PACE expects torch tensors) ---
    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / "chirp_data.pt"

    try:
        import torch

        # Core time-series arrays as torch tensors (PACE fit.py calls .to(device) on these)
        save_dict = {
            "time": torch.from_numpy(time_record_buffer),
            "dof_pos": torch.from_numpy(dof_pos_isaac),
            "des_dof_pos": torch.from_numpy(des_dof_isaac),
            "raw_chirp_pos": torch.from_numpy(raw_chirp_isaac),
            "dof_vel": torch.from_numpy(dof_vel_isaac),
            # Scalar metadata
            "kp": float(args.kp),
            "kd": float(args.kd),
            # Frequency metadata
            "pace_sim_frequency": 1.0 / pace_dt,
            "command_update_frequency": 1.0 / control_dt,
            "raw_read_frequency": 1.0 / read_dt,
            # Timing arrays (numpy for inspection, not used by fit.py)
            "command_update_times": command_update_times,
            "sample_times_raw": sample_times_raw,
            "pace_time": pace_time,
            "resample_method": ("des_dof_pos: true ZOH via np.searchsorted(command_update_times); "
                                "dof_pos: linear interp via np.interp(sample_times_raw); "
                                "raw_chirp_pos: ZOH via same command_update_times index"),
            # Robot description
            "joint_order": ISAAC_JOINT_ORDER,
            "motor_order": DEPLOY_JOINT_ORDER,
            "slave_map": SLAVE_MAP,
            "timestamp_source": "time.monotonic()",
            # Pipeline config (documenting what was active during collection)
            "filter_config": {
                "position_clip": "URDF joint limits (SetJointCommand)",
                "gravity_comp": "DISABLED",
                "friction_comp": "DISABLED",
                "encoder_safety": "direction-aware encoder limit (passive)",
                "urdf_safety": "direction-aware URDF limit (passive)",
            },
            "clip_config": {
                "urdf_joint_lower_rad": URDF_JOINT_LOWER_RAD,
                "urdf_joint_upper_rad": URDF_JOINT_UPPER_RAD,
            },
            "rate_limit_config": {"note": "No rate limit in position-control path."},
            "robot_suspended": args.robot_suspended,
            "notes": args.notes or "",
        }
        torch.save(save_dict, str(out_path))
        print(f"  Saved: {out_path} ({out_path.stat().st_size / 1024:.1f} KB)")

    except ImportError:
        # Fallback: save numpy dict for manual conversion
        print("  torch not available. Saving as .npz (convert to .pt before fitting).")
        np.savez_compressed(
            str(out_path.with_suffix(".npz")),
            time=time_record_buffer,
            dof_pos=dof_pos_isaac,
            des_dof_pos=des_dof_isaac,
            raw_chirp_pos=raw_chirp_isaac,
            dof_vel=dof_vel_isaac,
            kp=float(args.kp), kd=float(args.kd),
            joint_order=np.array(ISAAC_JOINT_ORDER),
            motor_order=np.array(DEPLOY_JOINT_ORDER),
            slave_map=np.array(SLAVE_MAP),
        )
        print(f"  To convert: python -c \"import torch, numpy; d=numpy.load('{out_path.with_suffix('.npz')}', allow_pickle=True); torch.save(dict(d), '{out_path}')\"")
        out_path = out_path.with_suffix(".npz")

    # --- Print summary ---
    print(f"\n{'='*70}")
    print(f"  Collection Summary")
    print(f"{'='*70}")
    print(f"  Output:        {out_path}")
    print(f"  Kp:            {args.kp}")
    print(f"  Kd:            {args.kd}")
    print(f"  Duration:      {time_record_buffer[-1]:.1f}s")
    print(f"  Steps:         {len(time_record_buffer)}")
    print(f"  Freq range:    {args.freq_min}-{args.freq_max} Hz")
    print(f"  Joint order:   Isaac training order (HipX→HipY→Knee grouped)")
    print(f"  Robot susp.:   {args.robot_suspended}")

    # Check if any clipping occurred
    n_clipped = np.sum(np.abs(raw_chirp_isaac - des_dof_isaac) > 1e-6)
    if n_clipped > 0:
        print(f"  ⚠  {n_clipped} total position clips detected (raw ≠ des)!")
    else:
        print(f"  ✓  No position clipping detected (raw == des)")

    shm.close()
    print("  Done.")


def _run_dry_run(args):
    """Dry-run mode — print what would happen without touching hardware."""
    control_dt = args.control_dt
    amps_deploy = np.array([
        args.amp_hipx, args.amp_hipy, args.amp_knee,
        args.amp_hipx, args.amp_hipy, args.amp_knee,
        args.amp_hipx, args.amp_hipy, args.amp_knee,
        args.amp_hipx, args.amp_hipy, args.amp_knee,
    ], dtype=np.float64)

    time_arr, chirp_arr = generate_chirp(
        duration=args.duration, dt=control_dt,
        f0=args.freq_min, f1=args.freq_max,
        amplitudes_deploy_order=amps_deploy,
    )

    print(f"  Chirp signal generated:")
    print(f"    Duration: {time_arr[-1]:.1f}s")
    print(f"    Steps: {len(time_arr)} at dt={control_dt:.4f}s")
    print(f"    Frequency: {args.freq_min} → {args.freq_max} Hz (linear chirp)")
    print(f"    Amplitudes (deployment order):")
    for i in range(12):
        print(f"      [{i}] {DEPLOY_JOINT_ORDER[i]}: ±{amps_deploy[i]:.3f} rad (peak={np.max(np.abs(chirp_arr[:, i])):.3f})")
    print()
    print(f"  [DRY-RUN] SHM write rate: {1.0/control_dt:.1f}Hz (RL-equivalent q_des update)")
    print(f"    kp={args.kp}, kd={args.kd}")
    print(f"    joint_cmd[i].goal_joint_pos = chirp[t] (ZOH between writes)")
    print(f"    joint_cmd[i].goal_joint_vel = 0")
    print(f"    joint_cmd[i].torque_feedforward = 0")
    print()
    print(f"  [DRY-RUN] SHM read rate: 200Hz (encoder sampling)")
    print(f"    robot_data.JointPosition[i]")
    print(f"    robot_data.JointVelocity[i]")
    print()
    print(f"  [DRY-RUN] Post-processing: resample to 400Hz for PACE sim alignment")
    print(f"    des_dof_pos: true ZOH via np.searchsorted(command_update_times)")
    print(f"    dof_pos:     linear interp via np.interp(sample_times_raw)")
    print(f"    pace_time:   np.arange(0, duration, pace_dt) — 400Hz grid")
    print()
    print(f"  [DRY-RUN] Output: {args.output_dir}/chirp_data.pt")
    print(f"  [DRY-RUN] Joint order remapping: deploy→Isaac (verified)")
    print()
    print(f"  [DRY-RUN] No hardware accessed. Add --enable-real-run to execute.")


# ============================================================================
# CLI
# ============================================================================

def main():
    parser = argparse.ArgumentParser(
        description="PACE Chirp Data Collection for MyDog — via SetJointCommand pipeline",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )

    # Safety / mode
    parser.add_argument("--enable-real-run", action="store_true",
                        help="Enable real robot control (default: dry-run)")
    parser.add_argument("--dry-run", action="store_true", default=True,
                        help="Dry-run mode: print what would happen, no hardware (default)")
    parser.add_argument("--yes", "-y", action="store_true",
                        help="Skip the 'YES' confirmation prompt")
    parser.add_argument("--force", action="store_true",
                        help="Proceed even if motors not all enabled or in fault")
    parser.add_argument("--robot-suspended", action="store_true", default=False,
                        help="Confirm robot is securely suspended (sets metadata flag)")

    # Control parameters
    parser.add_argument("--kp", type=float, default=80.0,
                        help="Position gain Kp (N·m/rad) [default: 80]")
    parser.add_argument("--kd", type=float, default=None,
                        help="Velocity gain Kd (N·m·s/rad). If unset, Kd = Kp * 0.025")
    parser.add_argument("--control-dt", type=float, default=0.05,
                        help="SHM write interval in seconds. "
                             "Must match RL SetJointCommand call rate for faithful ID. "
                             "RL runs at IMU_rate/decimation_20 ≈ 20Hz → 0.05s. "
                             "[default: 0.05 = 20Hz = RL-equivalent]")

    # Chirp parameters
    parser.add_argument("--duration", type=float, default=25.0,
                        help="Chirp duration in seconds [default: 25]")
    parser.add_argument("--freq-min", type=float, default=0.1,
                        help="Minimum chirp frequency in Hz [default: 0.1]")
    parser.add_argument("--freq-max", type=float, default=2.0,
                        help="Maximum chirp frequency in Hz [default: 2.0]")
    parser.add_argument("--amp-hipx", type=float, default=0.08,
                        help="HipX chirp amplitude in rad [default: 0.08]")
    parser.add_argument("--amp-hipy", type=float, default=0.12,
                        help="HipY chirp amplitude in rad [default: 0.12]")
    parser.add_argument("--amp-knee", type=float, default=0.20,
                        help="Knee chirp amplitude in rad [default: 0.20]")

    # Output
    parser.add_argument("--output-dir", type=str, default=None,
                        help="Output directory for chirp_data.pt. Auto-generated if unset.")
    parser.add_argument("--workspace", type=str, default="quardLeg",
                        help="Robot workspace name for SHM discovery [default: quardLeg]")
    parser.add_argument("--notes", type=str, default="",
                        help="Additional notes to store in metadata")

    args = parser.parse_args()

    # If --enable-real-run, disable --dry-run
    if args.enable_real_run:
        args.dry_run = False

    # Auto Kd if not set
    if args.kd is None:
        args.kd = args.kp * 0.025  # Kd = Kp * damping_ratio

    # Auto output dir based on kp
    if args.output_dir is None:
        script_dir = Path(__file__).resolve().parent
        args.output_dir = str(script_dir.parent / "data" / "pace_mydog" / f"kp_{int(args.kp)}")

    print(f"[CONFIG] Kp={args.kp}, Kd={args.kd:.2f}")
    print(f"[CONFIG] Chirp: {args.freq_min}-{args.freq_max}Hz, {args.duration}s")
    print(f"[CONFIG] Amps: HipX={args.amp_hipx}, HipY={args.amp_hipy}, Knee={args.amp_knee} rad")
    print(f"[CONFIG] Output: {args.output_dir}/chirp_data.pt")
    print()

    run_collection(args)


if __name__ == "__main__":
    main()
