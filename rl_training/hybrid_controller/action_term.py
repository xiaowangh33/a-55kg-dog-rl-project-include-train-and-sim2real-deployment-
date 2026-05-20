"""Custom Isaac Lab ActionTerm for the hybrid controller.

Replaces the default JointPositionAction when hybrid_controller_enable=True.
In process_actions (called once per env step): runs the full hybrid pipeline
  (gait → nominal → residual mix → wrench → tau_ff → set targets).
In apply_actions (called each sim sub-step): no-op (targets already set).

Usage in env config:
    from isaaclab.managers.action_manager import ActionTermCfg
    from .hybrid_controller.action_term import HybridActionTermCfg
    self.actions.joint_pos = HybridActionTermCfg(...)
"""

from __future__ import annotations

from dataclasses import MISSING
from typing import TYPE_CHECKING, Any

import os
import torch

from isaaclab.assets import Articulation
from isaaclab.managers.action_manager import ActionTerm, ActionTermCfg
from isaaclab.utils import configclass

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv


@configclass
class HybridActionTermCfg(ActionTermCfg):
    """Config for HybridActionTerm. Replaces JointPositionActionCfg in hybrid mode."""

    class_type: type[ActionTerm] = MISSING  # set below

    asset_name: str = "robot"
    joint_names: list[str] = MISSING
    joint_kp: float = 60.0
    joint_kd: float = 5.0
    action_scale_swing: float = 0.15
    action_scale_stance: float = 0.01
    action_clip: float = 1.5
    hybrid_cfg: dict[str, Any] | None = None


class HybridActionTerm(ActionTerm):
    cfg: HybridActionTermCfg
    """Action term that replaces joint_pos with hybrid (gait + wrench + residual).

    Config fields (from ActionTermCfg):
        asset_name: str = "robot"
        joint_kp: float = 60.0
        joint_kd: float = 5.0
        action_scale_swing: float = 0.15
        action_scale_stance: float = 0.01
        action_clip: float = 1.5
        hybrid_cfg: dict | None = None  # passed to hybrid modules
    """

    def __init__(self, cfg: HybridActionTermCfg, env: ManagerBasedEnv):
        super().__init__(cfg, env)

        self._asset: Articulation = self._env.scene[cfg.asset_name]
        self._joint_kp = getattr(cfg, "joint_kp", 60.0)
        self._joint_kd = getattr(cfg, "joint_kd", 5.0)
        self._action_scale_swing = getattr(cfg, "action_scale_swing", 0.15)
        self._action_scale_stance = getattr(cfg, "action_scale_stance", 0.01)
        self._action_clip = getattr(cfg, "action_clip", 1.5)
        self._hybrid_cfg = getattr(cfg, "hybrid_cfg", None)

        # Lazy-init containers
        self._initialized = False
        self._scheduler = None
        self._wrench = None
        self._nominal = None
        self._q_des_prev = None
        self._print_counter = 0
        self._kp = None  # cached Kp tensor, allocated on first use
        self._kd = None  # cached Kd tensor, allocated on first use

    @property
    def action_dim(self) -> int:
        return 12  # 12 joint residual actions

    @property
    def raw_actions(self) -> torch.Tensor:
        return self._raw_actions

    @property
    def processed_actions(self) -> torch.Tensor:
        return self._processed_actions

    def process_actions(self, actions: torch.Tensor):
        """Run hybrid controller pipeline once per env step."""
        self._raw_actions = actions
        self._processed_actions = actions

        self._ensure_init()

        E = self.num_envs
        device = self.device

        # Clip
        a = actions.clamp(-self._action_clip, self._action_clip)

        # ── 0. Generate velocity commands (before gait step) ──
        if self._play_fixed_vx is not None:
            self._cmd_vx[:] = float(self._play_fixed_vx)
            self._cmd_vy[:] = float(self._play_fixed_vy or 0.0)
            self._cmd_yaw[:] = float(self._play_fixed_yawrate or 0.0)
        elif self._print_counter == 1 or self._print_counter % 500 == 0:
            # Generate commands matching config ranges (Isaac manager runs after us)
            # Resample every 10s = 500 steps @ 0.02s/dt
            vx_lo, vx_hi = 0.08, 0.14
            self._cmd_vx = vx_lo + (vx_hi - vx_lo) * torch.rand(E, device=device)
            self._cmd_vy.zero_()
            self._cmd_yaw.zero_()
        if self._print_counter <= 1:
            print(f"[Hybrid-CMD] vx_cmd mean={self._cmd_vx.mean().item():.4f} "
                  f"range=[{self._cmd_vx.min().item():.4f},{self._cmd_vx.max().item():.4f}]",
                  flush=True)
        self._wrench._vx_cmd = self._cmd_vx

        # ── 1. Advance gait (or skip if disabled) ──
        if self._gait_schedule_enable:
            gs = self._scheduler.step()
        else:
            gs = {
                "contact_coeff": torch.ones(E, 4, device=device),
                "swing_phase": torch.zeros(E, 4, device=device),
                "current_swing_leg": -torch.ones(E, dtype=torch.long, device=device),
                "gait_phase": torch.zeros(E, device=device),
            }
        # Gait order (FR,FL,HR,HL) → internal (FL,FR,HL,HR)
        cc_int = gs["contact_coeff"][:, self._gait_to_internal]
        sw_int = gs["swing_phase"][:, self._gait_to_internal]

        # Apply min_swing_contact_coeff
        if self._min_swing_cc > 0.0:
            cc_int = cc_int.clamp(min=self._min_swing_cc)

        # Ensure at most 1 swing leg
        swing_mask = (1.0 - cc_int) > 0.3
        n_swing = swing_mask.sum(dim=1)
        bad = n_swing > 1
        if bad.any():
            cc_int[bad] = 1.0
            sw_int[bad] = 0.0

        # ── 2. Get robot state ──
        robot = self._asset
        joint_pos = robot.data.joint_pos
        joint_vel = robot.data.joint_vel
        base_pos = robot.data.root_pos_w
        base_quat = robot.data.root_quat_w
        base_ang_vel = robot.data.root_ang_vel_w

        # RPY from quat
        qw, qx, qy, qz = base_quat[:, 0], base_quat[:, 1], base_quat[:, 2], base_quat[:, 3]
        R = torch.zeros(E, 3, 3, device=device)
        R[:, 0, 0] = 1 - 2*qy*qy - 2*qz*qz
        R[:, 0, 1] = 2*qx*qy - 2*qz*qw
        R[:, 0, 2] = 2*qx*qz + 2*qy*qw
        R[:, 1, 0] = 2*qx*qy + 2*qz*qw
        R[:, 1, 1] = 1 - 2*qx*qx - 2*qz*qz
        R[:, 1, 2] = 2*qy*qz - 2*qx*qw
        R[:, 2, 0] = 2*qx*qz - 2*qy*qw
        R[:, 2, 1] = 2*qy*qz + 2*qx*qw
        R[:, 2, 2] = 1 - 2*qx*qx - 2*qy*qy
        roll = torch.atan2(R[:, 2, 1], R[:, 2, 2])
        pitch = torch.asin(-R[:, 2, 0].clamp(-1, 1))
        yaw = torch.atan2(R[:, 1, 0], R[:, 0, 0])
        base_rpy = torch.stack([roll, pitch, yaw], dim=-1)

        # ── 3. Nominal gait (or default standing pose) ──
        if self._nominal_gait_enable:
            q_nom = self._nominal.compute(gs["swing_phase"], gs["contact_coeff"],
                                           gs["current_swing_leg"], joint_pos)
        else:
            q_nom = self._default_pose  # RL learns swing on its own

        # ── 4. RL residual mix ──
        from .hybrid_action import hybrid_action_mix
        q_des = hybrid_action_mix(a, q_nom, cc_int,
                                  self._action_scale_swing,
                                  self._action_scale_stance,
                                  self._action_clip)

        # ── 5. Foot FK + Jacobian ──
        from .jacobian import compute_foot_positions, compute_foot_jacobians
        fp_body = compute_foot_positions(joint_pos)
        J_body = compute_foot_jacobians(joint_pos)
        # World-frame
        fp_3d = fp_body.reshape(-1, 4, 3)
        fp_world = torch.bmm(R, fp_3d.transpose(1, 2)).transpose(1, 2) + base_pos.unsqueeze(1)
        J_world = torch.zeros_like(J_body)
        for leg in range(4):
            J_world[:, leg, :, :] = torch.bmm(R, J_body[:, leg, :, :])

        # ── 6. 6D wrench → tau_ff ──
        base_height = base_pos[:, 2]
        self._wrench.set_yaw_des(yaw)
        result = self._wrench.compute(
            base_pos=base_pos, base_rpy=base_rpy, base_ang_vel=base_ang_vel,
            foot_pos=fp_world.reshape(-1, 12), foot_jac=J_world,
            contact_coeff=cc_int, base_height=base_height,
        )
        tau_ff = result["tau_ff"]

        # ── 7. Write targets to articulation data buffers ──
        # Stage 0 hard-override test: force default pose, zero tau_ff.
        # If robot still collapses, the problem is upstream (URDF, joint order, etc.)
        if self._training_stage == 0:
            q_des = self._default_pose
            tau_ff.zero_()

        robot.set_joint_position_target(q_des)
        robot.set_joint_velocity_target(torch.zeros_like(q_des))
        robot.set_joint_effort_target(tau_ff)
        # Set Kp/Kd on first call only (cached)
        if self._kp is None:
            self._kp = torch.full((E, 12), 200.0, device=device)
            self._kd = torch.full((E, 12), 5.0, device=device)
        if robot._data.joint_stiffness.abs().sum() < 1e-3:
            robot._data.joint_stiffness[:] = self._kp
            robot._data.joint_damping[:] = self._kd

        # ── 8. Periodic print for verification ──
        self._print_counter += 1
        # Print first 3 steps with full diagnostics
        if self._print_counter <= 3:
            e0 = 0
            jn = robot.joint_names
            dp_isaac = robot.data.default_joint_pos[e0].cpu().tolist()
            jp = robot.data.joint_pos[e0].cpu().tolist()
            our_dp = self._default_pose[e0].cpu().tolist()
            print(f"[Hybrid] step={self._print_counter} stage={self._training_stage}", flush=True)
            print(f"  robot joint_names: {jn}", flush=True)
            print(f"  URDF default_joint_pos: {[round(v,3) for v in dp_isaac]}", flush=True)
            print(f"  our   _default_pose   : {[round(v,3) for v in our_dp]}", flush=True)
            print(f"  actual joint_pos     : {[round(v,3) for v in jp]}", flush=True)
            print(f"  joint_pos_target     : {robot._data.joint_pos_target[e0].cpu().tolist()}", flush=True)
            print(f"  joint_effort_target  : {robot._data.joint_effort_target[e0].cpu().tolist()}", flush=True)
            print(f"  stiffness: {robot._data.joint_stiffness[e0].cpu().tolist()}", flush=True)
            print(f"  damping:   {robot._data.joint_damping[e0].cpu().tolist()}", flush=True)
            # Per-leg check
            for leg_name, start in [("FL",0),("FR",3),("HL",6),("HR",9)]:
                dp_leg = dp_isaac[start:start+3]
                our_leg = our_dp[start:start+3]
                jp_leg = jp[start:start+3]
                mismatch = any(abs(dp_leg[i]-our_leg[i])>0.01 for i in range(3))
                print(f"  {leg_name}: URDF={[round(v,3) for v in dp_leg]}"
                      f" ours={[round(v,3) for v in our_leg]}"
                      f" actual={[round(v,3) for v in jp_leg]}"
                      f" {'MISMATCH!' if mismatch else 'OK'}", flush=True)
        if self._print_counter % 250 == 0:
            e0 = 0  # print env 0
            c0 = cc_int[e0].cpu().numpy()
            fz = result['contact_forces'][e0, :, 2]  # per-leg Fz
            foot_z = fp_world.reshape(-1, 4, 3)[e0, :, 2]  # foot world z
            print(f"[Hybrid] stage={self._training_stage} step={self._print_counter} "
                  f"gait_phase={gs['gait_phase'][e0].item():.2f} "
                  f"swing_leg={gs['current_swing_leg'][e0].item()} "
                  f"n_swing={swing_mask[e0].sum().item():.0f} "
                  f"cc=[{c0[0]:.2f},{c0[1]:.2f},{c0[2]:.2f},{c0[3]:.2f}] "
                  f"Fz_per_leg=[{fz[0].item():.0f},{fz[1].item():.0f},{fz[2].item():.0f},{fz[3].item():.0f}]N "
                  f"foot_z=[{foot_z[0].item():.3f},{foot_z[1].item():.3f},{foot_z[2].item():.3f},{foot_z[3].item():.3f}]m "
                  f"base_pitch={base_rpy[e0,1].item():.3f}rad "
                  f"vx_cmd={self._cmd_vx[e0].item():.3f}m/s",
                  flush=True)
            if self._print_counter % 1000 == 0:
                # Detailed per-step print for gait transitions
                sw_leg = gs['current_swing_leg'][e0].item()
                print(f"[Hybrid-DETAIL] sw_leg={sw_leg} "
                      f"swing_phase={gs['swing_phase'][e0].cpu().numpy()} "
                      f"tau_ff_norm={tau_ff[e0].norm().item():.1f}Nm "
                      f"Fz_des={self._wrench.wrench_des[e0,2].item():.0f}N "
                      f"Fx_des={self._wrench.wrench_des[e0,0].item():.1f}N "
                      f"fr={self._wrench.friction_ratio[e0].cpu().numpy()} "
                      f"q_res_norm={(q_des[e0]-q_nom[e0]).norm().item():.3f}rad",
                      flush=True)

        self._q_des_prev = q_des

    def apply_actions(self):
        """No-op: targets already set in process_actions via set_joint_*_target."""
        pass

    # ── Internal ──
    def _ensure_init(self):
        if self._initialized:
            return
        from .gait_scheduler import GaitScheduler
        from .wrench_allocator import WrenchAllocator
        from .nominal_gait import NominalGait

        E = self.num_envs
        device = self.device
        dt = self._env.step_dt  # env step dt (physics_dt * decimation)

        # Velocity command cache (read from Isaac command manager each step)
        self._cmd_vx = torch.zeros(E, device=device)
        self._cmd_vy = torch.zeros(E, device=device)
        self._cmd_yaw = torch.zeros(E, device=device)
        self._play_fixed_vx = os.environ.get("HYBRID_FIXED_VX")
        self._play_fixed_vy = os.environ.get("HYBRID_FIXED_VY")
        self._play_fixed_yawrate = os.environ.get("HYBRID_FIXED_YAWRATE")

        hcfg = self._hybrid_cfg or {}
        gc = hcfg.get("gait", {})
        self._scheduler = GaitScheduler(
            num_envs=E, device=str(device), dt=dt,
            cycle_time=gc.get("cycle_time", 4.0),
            swing_time=gc.get("swing_time", 0.7),
            stance_hold_time=gc.get("stance_hold_time", 0.3),
            ramp_time=gc.get("ramp_time", 0.2),
            init_hold_time=gc.get("init_hold_time", 1.0),
            leg_sequence=gc.get("leg_sequence", (0, 2, 1, 3)),
        )
        wc = hcfg.get("wrench", {})
        self._wrench = WrenchAllocator(
            num_envs=E, device=str(device), dt=dt,
            **{k: v for k, v in wc.items()
               if k in ["robot_mass","gravity","Kz","Dz","z_des","Kroll","Droll",
                        "Kpitch","Dpitch","Kyaw","Dyaw","Dx","Dy",
                        "K_vx","K_vy","K_yaw_rate","K_yaw_hold",
                        "friction_mu","fz_max_factor","horizontal_max_factor",
                        "regularization"]},
        )
        # Apply full wrench switches
        self._wrench.full_wrench_enable = bool(wc.get("full_wrench_enable", True))
        self._wrench.fx_enable = bool(wc.get("fx_enable", True))
        self._wrench.fy_enable = bool(wc.get("fy_enable", True))
        self._wrench.mz_enable = bool(wc.get("mz_enable", True))
        # Limit Fx tracking gain early in training to prevent forward body lean
        stage = hcfg.get("training_stage", 5)
        self._wrench._fx_gain_mult = 0.3 if stage == 5 else 1.0

        self._nominal = NominalGait(
            num_envs=E, device=str(device), dt=dt,
            swing_height=hcfg.get("swing_height", 0.02),
            step_length=hcfg.get("step_length", 0.0),
        )
        self._q_des_prev = torch.zeros(E, 12, device=device)
        self._initialized = True
        self._training_stage = hcfg.get("training_stage", 0)
        self._gait_schedule_enable = hcfg.get("gait_schedule_enable", False)
        self._nominal_gait_enable = hcfg.get("nominal_gait_enable", False)
        self._min_swing_cc = hcfg.get("min_swing_contact_coeff", 1.0)
        # Isaac joint order: HipX(FL,FR,HL,HR), HipY(FL,FR,HL,HR), Knee(FL,FR,HL,HR)
        # Use URDF default_joint_pos directly (correct order, from robot asset)
        self._default_pose = self._asset.data.default_joint_pos.clone()
        # Build mapping: leg_idx (0=FL,1=FR,2=HL,3=HR) → joint indices
        # idx_hipx = leg_idx, idx_hipy = 4 + leg_idx, idx_knee = 8 + leg_idx
        self._leg_joint_map = torch.tensor([
            [0, 4, 8],   # FL: HipX=0, HipY=4, Knee=8
            [1, 5, 9],   # FR: HipX=1, HipY=5, Knee=9
            [2, 6, 10],  # HL: HipX=2, HipY=6, Knee=10
            [3, 7, 11],  # HR: HipX=3, HipY=7, Knee=11
        ], device=device, dtype=torch.long)
        # Gait-to-internal mapping (gait: FR=0,FL=1,HR=2,HL=3 → internal: FL=0,FR=1,HL=2,HR=3)
        self._gait_to_internal = torch.tensor([1, 0, 3, 2], device=device, dtype=torch.long)
        print(f"[HybridActionTerm] Initialized: {E} envs, dt={dt:.4f}s"
              f" stage={self._training_stage} gait_en={self._gait_schedule_enable}"
              f" nominal_en={self._nominal_gait_enable}"
              f" min_swing_cc={self._min_swing_cc}"
              f" joint_names[0:4]={self._asset.joint_names[:4]}", flush=True)

    def _ensure_reset(self, env_ids):
        """Reset hybrid state for specified envs (called on episode reset)."""
        if not self._initialized:
            return
        self._scheduler.reset(env_ids)
        self._wrench.reset(env_ids)
        self._nominal.reset(env_ids)
        self._q_des_prev[env_ids] = 0.0


# Deferred assignment: HybridActionTermCfg needs HybridActionTerm which is defined after
HybridActionTermCfg.class_type = HybridActionTerm  # type: ignore[assignment]
