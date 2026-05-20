"""Isaac Lab MDP integration: custom action, observation, and reward functions
for the hybrid controller (gait + 6D wrench + nominal gait + RL residual).

These functions are designed to be used as `func` arguments in
ObservationTermCfg and RewardTermCfg, and as a custom action processor.
"""

import torch
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv


# ────────────────────────────────────────────────────────────────────────────
#  Global hybrid controller instances (one per env, created lazily)
# ────────────────────────────────────────────────────────────────────────────
_HYBRID_INSTANCES = {}  # env_id → dict of (scheduler, wrench, nominal_gait)


def _get_or_create_hybrid(
    env: "ManagerBasedEnv",
    cfg: dict | None = None,
) -> dict:
    """Lazily create hybrid controller components for an env."""
    env_id = id(env)
    if env_id not in _HYBRID_INSTANCES:
        from .gait_scheduler import GaitScheduler
        from .wrench_allocator import WrenchAllocator
        from .nominal_gait import NominalGait

        num_envs = env.num_envs
        device = env.device
        dt = env.step_dt  # physics dt × decimation

        if cfg is None:
            cfg = {}

        gait_cfg = cfg.get("gait", {})
        scheduler = GaitScheduler(
            num_envs=num_envs, device=str(device), dt=dt,
            cycle_time=gait_cfg.get("cycle_time", 4.0),
            swing_time=gait_cfg.get("swing_time", 0.7),
            stance_hold_time=gait_cfg.get("stance_hold_time", 0.3),
            ramp_time=gait_cfg.get("ramp_time", 0.2),
            init_hold_time=gait_cfg.get("init_hold_time", 1.0),
            leg_sequence=gait_cfg.get("leg_sequence", (0, 2, 1, 3)),
        )

        wrench_cfg = cfg.get("wrench", {})
        wrench = WrenchAllocator(
            num_envs=num_envs, device=str(device), dt=dt,
            **{k: v for k, v in wrench_cfg.items() if k != "full_wrench_enable"
               and k != "fx_enable" and k != "fy_enable" and k != "mz_enable"},
        )
        # Apply full wrench switches
        if "full_wrench_enable" in wrench_cfg:
            wrench.full_wrench_enable = bool(wrench_cfg["full_wrench_enable"])
            wrench.fx_enable = bool(wrench_cfg.get("fx_enable", True))
            wrench.fy_enable = bool(wrench_cfg.get("fy_enable", True))
            wrench.mz_enable = bool(wrench_cfg.get("mz_enable", True))

        nominal = NominalGait(
            num_envs=num_envs, device=str(device), dt=dt,
            swing_height=cfg.get("swing_height", 0.02),
            step_length=cfg.get("step_length", 0.0),
        )

        _HYBRID_INSTANCES[env_id] = {
            "scheduler": scheduler,
            "wrench": wrench,
            "nominal": nominal,
            "q_des_prev": torch.zeros(num_envs, 12, device=device),
        }
    return _HYBRID_INSTANCES[env_id]


# ────────────────────────────────────────────────────────────────────────────
#  Custom action processor (replaces JointPositionAction)
# ────────────────────────────────────────────────────────────────────────────

def apply_hybrid_action(
    raw_actions: torch.Tensor,   # (num_envs, 12) RL policy output
    env: "ManagerBasedEnv",
    hybrid_cfg: dict | None = None,
    action_scale_swing: float = 0.15,
    action_scale_stance: float = 0.01,
    action_clip: float = 1.5,
    joint_kp: float = 60.0,
    joint_kd: float = 5.0,
) -> None:
    """Process RL action through hybrid controller pipeline.

    This function is designed to be called from a custom ActionTerm's
    process_actions and apply_actions methods, or directly from an env override.

    Steps:
      1. Gait scheduler → contact_coeff, swing_phase
      2. Nominal gait → q_nominal
      3. RL residual mixing → q_des
      4. 6D wrench allocator → tau_ff
      5. Apply: joint_pos_target = q_des, joint_effort_target = tau_ff
         Also set joint stiffness/damping for explicit PD.
    """
    if hybrid_cfg is None:
        hybrid_cfg = {}

    h = _get_or_create_hybrid(env, hybrid_cfg)
    scheduler = h["scheduler"]
    wrench = h["wrench"]
    nominal = h["nominal"]

    # Clip raw actions
    actions = raw_actions.clamp(-action_clip, action_clip)

    # ── 1. Advance gait ──
    gait_state = scheduler.step()

    # Convert gait order → internal (joint) order
    # gait order: FR=0, FL=1, HR=2, HL=3  →  internal: FL=0, FR=1, HL=2, HR=3
    G2I = torch.tensor([1, 0, 3, 2], device=env.device, dtype=torch.long)
    contact_coeff_int = gait_state["contact_coeff"][:, G2I]  # (E, 4) internal
    swing_phase_int = gait_state["swing_phase"][:, G2I]

    # ── 2. Get robot state ──
    robot = env.scene["robot"]
    joint_pos = robot.data.joint_pos  # (E, 12)
    joint_vel = robot.data.joint_vel  # (E, 12)
    base_pos = robot.data.root_pos_w  # (E, 3)
    base_quat = robot.data.root_quat_w  # (E, 4) w,x,y,z
    base_lin_vel = robot.data.root_lin_vel_w  # (E, 3)
    base_ang_vel = robot.data.root_ang_vel_w  # (E, 3)

    # ── 3. Compute base rotation, rpy ──
    # quaternion to rotation matrix
    qw, qx, qy, qz = base_quat[:, 0], base_quat[:, 1], base_quat[:, 2], base_quat[:, 3]
    R = torch.zeros(env.num_envs, 3, 3, device=env.device)
    R[:, 0, 0] = 1 - 2*qy*qy - 2*qz*qz
    R[:, 0, 1] = 2*qx*qy - 2*qz*qw
    R[:, 0, 2] = 2*qx*qz + 2*qy*qw
    R[:, 1, 0] = 2*qx*qy + 2*qz*qw
    R[:, 1, 1] = 1 - 2*qx*qx - 2*qz*qz
    R[:, 1, 2] = 2*qy*qz - 2*qx*qw
    R[:, 2, 0] = 2*qx*qz - 2*qy*qw
    R[:, 2, 1] = 2*qy*qz + 2*qx*qw
    R[:, 2, 2] = 1 - 2*qx*qx - 2*qy*qy

    # rpy from rotation matrix
    roll = torch.atan2(R[:, 2, 1], R[:, 2, 2])
    pitch = torch.asin(-R[:, 2, 0].clamp(-1, 1))
    yaw = torch.atan2(R[:, 1, 0], R[:, 0, 0])
    base_rpy = torch.stack([roll, pitch, yaw], dim=-1)

    # ── 4. Nominal gait ──
    q_nominal = nominal.compute(
        gait_state["swing_phase"], gait_state["contact_coeff"],
        gait_state["current_swing_leg"], joint_pos)

    # ── 5. RL residual mixing ──
    from .hybrid_action import hybrid_action_mix
    q_des = hybrid_action_mix(
        actions, q_nominal, contact_coeff_int,
        action_scale_swing, action_scale_stance, action_clip)

    # ── 6. Foot positions and Jacobians (analytic, body frame) ──
    from .jacobian import compute_foot_positions, compute_foot_jacobians
    foot_pos_body = compute_foot_positions(joint_pos)  # (E, 12) body frame
    foot_jac_body = compute_foot_jacobians(joint_pos)  # (E, 4, 3, 12) body frame

    # Convert foot positions to world for wrench computation
    foot_pos_3d = foot_pos_body.reshape(-1, 4, 3)
    foot_pos_world_3d = torch.bmm(R, foot_pos_3d.transpose(1, 2)).transpose(1, 2)
    foot_pos_world_3d = foot_pos_world_3d + base_pos.unsqueeze(1)
    foot_pos_world = foot_pos_world_3d.reshape(-1, 12)

    # Convert Jacobians to world frame
    foot_jac_world = torch.zeros_like(foot_jac_body)
    for leg in range(4):
        foot_jac_world[:, leg, :, :] = torch.bmm(R, foot_jac_body[:, leg, :, :])

    # ── 7. 6D wrench allocator ──
    base_height = base_pos[:, 2]
    wrench.set_yaw_des(yaw)

    result = wrench.compute(
        base_pos=base_pos,
        base_rpy=base_rpy,
        base_ang_vel=base_ang_vel,
        foot_pos=foot_pos_world,
        foot_jac=foot_jac_world,
        contact_coeff=contact_coeff_int,
        base_height=base_height,
    )
    tau_ff = result["tau_ff"]  # (E, 12)

    # ── 8. Apply to robot ──
    # Set joint targets in internal buffers (will be written to sim by env step)
    # Position + velocity target for PD
    robot.set_joint_position_target(q_des)
    robot.set_joint_velocity_target(torch.zeros_like(q_des))
    # Feedforward effort (additive to PD torque in PhysX drive mode)
    robot.set_joint_effort_target(tau_ff)

    # Set stiffness/damping in internal data buffers
    # (will be written to sim alongside position/velocity/effort targets)
    kp = torch.full((env.num_envs, 12), joint_kp, device=env.device)
    kd = torch.full((env.num_envs, 12), joint_kd, device=env.device)
    robot._data.joint_stiffness[:] = kp
    robot._data.joint_damping[:] = kd

    # Store for next step
    h["q_des_prev"] = q_des


# ────────────────────────────────────────────────────────────────────────────
#  Observation terms for hybrid controller
# ────────────────────────────────────────────────────────────────────────────

def hybrid_contact_coeff(env: "ManagerBasedEnv") -> torch.Tensor:
    """Return per-leg contact coefficients (internal order FL,FR,HL,HR). Shape: (E, 4)."""
    h = _HYBRID_INSTANCES.get(id(env))
    if h is None:
        return torch.ones(env.num_envs, 4, device=env.device)
    G2I = torch.tensor([1, 0, 3, 2], device=env.device, dtype=torch.long)
    return h["scheduler"].contact_coeff[:, G2I]


def hybrid_swing_phase(env: "ManagerBasedEnv") -> torch.Tensor:
    """Return per-leg swing phase (internal order). Shape: (E, 4)."""
    h = _HYBRID_INSTANCES.get(id(env))
    if h is None:
        return torch.zeros(env.num_envs, 4, device=env.device)
    G2I = torch.tensor([1, 0, 3, 2], device=env.device, dtype=torch.long)
    return h["scheduler"].swing_phase[:, G2I]


def hybrid_gait_phase(env: "ManagerBasedEnv") -> torch.Tensor:
    """Return global gait phase. Shape: (E, 1)."""
    h = _HYBRID_INSTANCES.get(id(env))
    if h is None:
        return torch.zeros(env.num_envs, 1, device=env.device)
    return h["scheduler"].phase.unsqueeze(-1)


def hybrid_foot_positions(env: "ManagerBasedEnv") -> torch.Tensor:
    """Return foot positions in body frame (internal order). Shape: (E, 12)."""
    robot = env.scene["robot"]
    joint_pos = robot.data.joint_pos
    from .jacobian import compute_foot_positions
    return compute_foot_positions(joint_pos)


# ────────────────────────────────────────────────────────────────────────────
#  Reward terms for hybrid controller
# ────────────────────────────────────────────────────────────────────────────

def hybrid_tau_ff_small(env: "ManagerBasedEnv") -> torch.Tensor:
    """Penalize large feedforward torques."""
    h = _HYBRID_INSTANCES.get(id(env))
    if h is None:
        return torch.zeros(env.num_envs, device=env.device)
    tau_ff = h["wrench"].tau_ff
    return -tau_ff.square().sum(dim=-1)


def hybrid_friction_cone_violation(env: "ManagerBasedEnv") -> torch.Tensor:
    """Penalize friction cone violation (friction_ratio > 1)."""
    h = _HYBRID_INSTANCES.get(id(env))
    if h is None:
        return torch.zeros(env.num_envs, device=env.device)
    fr = h["wrench"].friction_ratio  # (E, 4)
    return -torch.relu(fr - 1.0).sum(dim=-1)


def hybrid_foot_clearance(env: "ManagerBasedEnv") -> torch.Tensor:
    """Reward swing foot clearance (foot not touching ground during swing)."""
    h = _HYBRID_INSTANCES.get(id(env))
    if h is None:
        return torch.zeros(env.num_envs, device=env.device)
    sw_phase = h["scheduler"].swing_phase  # (E, 4) gait order
    G2I = torch.tensor([1, 0, 3, 2], device=env.device, dtype=torch.long)
    sw_int = sw_phase[:, G2I]  # (E, 4) internal
    robot = env.scene["robot"]
    joint_pos = robot.data.joint_pos
    from .jacobian import compute_foot_positions
    foot_z = compute_foot_positions(joint_pos)[:, 2::3]  # (E, 4) z per leg
    # During swing, foot should be above stance foot z
    in_swing = (sw_int > 0.1).float()
    clearance = (foot_z - foot_z.mean(dim=-1, keepdim=True))
    return (in_swing * torch.relu(clearance)).sum(dim=-1)


def hybrid_contact_schedule_consistency(env: "ManagerBasedEnv") -> torch.Tensor:
    """Reward contact forces matching schedule (stance=high force, swing=low force)."""
    h = _HYBRID_INSTANCES.get(id(env))
    if h is None:
        return torch.zeros(env.num_envs, device=env.device)
    cc = h["scheduler"].contact_coeff  # (E, 4) gait order
    G2I = torch.tensor([1, 0, 3, 2], device=env.device, dtype=torch.long)
    cc_int = cc[:, G2I]
    forces = h["wrench"].contact_forces[:, :, 2]  # (E, 4) Fz
    # Stance legs should have force; swing legs should not
    consistency = -(1.0 - cc_int) * forces.abs()  # penalty for force on swing legs
    return consistency.sum(dim=-1)


def reset_hybrid_controller(env: "ManagerBasedEnv", env_ids: torch.Tensor):
    """Reset hybrid controller state for specified envs."""
    h = _HYBRID_INSTANCES.get(id(env))
    if h is not None:
        h["scheduler"].reset(env_ids)
        h["wrench"].reset(env_ids)
        h["nominal"].reset(env_ids)
