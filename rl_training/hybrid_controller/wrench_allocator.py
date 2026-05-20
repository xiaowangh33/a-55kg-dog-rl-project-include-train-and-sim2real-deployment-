"""6D wrench allocator in PyTorch (batched, differentiable-capable).

Solves for per-leg 3D contact forces given desired body wrench,
then converts to joint feedforward torque via J^T * F.

Force convention (world frame, z-up):
  f_i = [fx, fy, fz] = ground reaction force ON robot from foot i
  fz > 0 -> upward (ground pushes robot up)
  Robot-applied force at foot = -f_i
  tau_ff = J^T * (-f_i)  (J maps from body origin, LOCAL_WORLD_ALIGNED)

Wrench on body from foot i:
  F_body = f_i (ground reaction)
  M_body = r_i x f_i

Batch architecture:
  - All envs solved simultaneously via [E,12,12] normal equations.
  - No per-environment Python loops in compute().
  - Stance/swing masking via column-zeroing + per-variable regularization.
"""

import torch
import math


class WrenchAllocator:
    """Batch 6D wrench -> per-leg 3D force -> tau_ff via least squares."""

    # Isaac joint order: HipX(FL,FR,HL,HR)=0-3, HipY(FL,FR,HL,HR)=4-7, Knee(FL,FR,HL,HR)=8-11
    # Per-leg joint indices: FL(0,4,8), FR(1,5,9), HL(2,6,10), HR(3,7,11)
    LEG_JOINT_IDX = torch.tensor([[0,4,8],[1,5,9],[2,6,10],[3,7,11]], dtype=torch.long)

    def __init__(
        self,
        num_envs: int,
        device: str = "cuda:0",
        robot_mass: float = 55.0,
        gravity: float = 9.81,
        # Fz PD
        Kz: float = 3000.0, Dz: float = 200.0, z_des: float = 0.38,
        # Roll/pitch PD
        Kroll: float = 200.0, Droll: float = 30.0,
        Kpitch: float = 400.0, Dpitch: float = 40.0,
        # Yaw PD
        Kyaw: float = 10.0, Dyaw: float = 2.0,
        # Horizontal damping
        Dx: float = 10.0, Dy: float = 10.0,
        # Velocity tracking
        K_vx: float = 0.0, K_vy: float = 0.0,
        K_yaw_rate: float = 0.0, K_yaw_hold: float = 0.0,
        # Constraints
        friction_mu: float = 0.6,
        fz_max_factor: float = 2.5,
        horizontal_max_factor: float = 0.5,
        regularization: float = 1e-4,
        # Full wrench switches
        full_wrench_enable: bool = True,
        fx_enable: bool = True, fy_enable: bool = True,
        mz_enable: bool = True,
        # Leg dimensions
        L1: float = 0.33, L2: float = 0.331,
        dt: float = 0.02,
    ):
        self.num_envs = num_envs
        self.device = device
        self.mass = robot_mass
        self.g = gravity
        self.total_weight = self.mass * self.g

        self.Kz, self.Dz, self.z_des = Kz, Dz, z_des
        self.Kroll, self.Droll = Kroll, Droll
        self.Kpitch, self.Dpitch = Kpitch, Dpitch
        self.Kyaw, self.Dyaw = Kyaw, Dyaw
        self.Dx, self.Dy = Dx, Dy
        self.K_vx, self.K_vy = K_vx, K_vy
        self.K_yaw_rate, self.K_yaw_hold = K_yaw_rate, K_yaw_hold
        self.friction_mu = friction_mu
        self.fz_max_factor = fz_max_factor
        self.horizontal_max_factor = horizontal_max_factor
        self.regularization = regularization
        self.full_wrench_enable = full_wrench_enable
        self.fx_enable, self.fy_enable = fx_enable, fy_enable
        self.mz_enable = mz_enable
        self.L1, self.L2 = L1, L2
        self.dt = dt

        # State for finite-difference velocity estimation
        self._last_base_height = torch.zeros(num_envs, device=device)
        self._last_base_pos = torch.zeros(num_envs, 3, device=device)
        self._base_v = torch.zeros(num_envs, 3, device=device)
        self._base_v_xy = torch.zeros(num_envs, 2, device=device)
        self._yaw_des = torch.zeros(num_envs, device=device)
        self._yaw_des_set = torch.zeros(num_envs, dtype=torch.bool, device=device)

        # Output buffers
        self.wrench_des = torch.zeros(num_envs, 6, device=device)
        self.wrench_act = torch.zeros(num_envs, 6, device=device)
        self.contact_forces = torch.zeros(num_envs, 4, 3, device=device)  # per-leg 3D force
        self.tau_ff = torch.zeros(num_envs, 12, device=device)
        self.friction_ratio = torch.zeros(num_envs, 4, device=device)
        self.cop = torch.zeros(num_envs, 2, device=device)

        # Fx tracking gain multiplier (set externally for curriculum)
        self._fx_gain_mult = 1.0

        # Per-step diagnostics (updated each compute())
        self._Fx_des = torch.zeros(num_envs, device=device)
        self._Fy_des = torch.zeros(num_envs, device=device)
        self._friction_ratio = self.friction_ratio
        self._vx_body = torch.zeros(num_envs, device=device)
        self._vx_err = torch.zeros(num_envs, device=device)
        self._vx_cmd = torch.zeros(num_envs, device=device)

        # Precomputed eye_12 for regularization
        self._I12 = torch.eye(12, device=device)

    def set_yaw_des(self, yaw: torch.Tensor):
        """Latch desired yaw once at experiment start."""
        mask = ~self._yaw_des_set
        self._yaw_des[mask] = yaw[mask]
        self._yaw_des_set[mask] = True

    # ------------------------------------------------------------------
    # Batched compute (no per-env loops)
    # ------------------------------------------------------------------
    def compute(
        self,
        base_pos: torch.Tensor,         # (E, 3)
        base_rpy: torch.Tensor,         # (E, 3)
        base_ang_vel: torch.Tensor,     # (E, 3)
        foot_pos: torch.Tensor,         # (E, 12)
        foot_jac: torch.Tensor,         # (E, 4, 3, 12)
        contact_coeff: torch.Tensor,    # (E, 4)
        base_height: torch.Tensor,      # (E,)
    ) -> dict:
        """Batched compute: solves all envs in parallel with no env-dim loop."""
        E = self.num_envs
        device = self.device

        # ---- 1. Estimate base velocity ----
        first = (self._last_base_pos.abs().sum(dim=1) < 1e-6).float()
        self._last_base_pos = torch.where(
            first.unsqueeze(-1).bool(), base_pos, self._last_base_pos)
        self._last_base_height = torch.where(
            first.bool(), base_height, self._last_base_height)

        self._base_v = (base_pos - self._last_base_pos) / max(self.dt, 1e-6)
        self._last_base_pos = base_pos.clone()
        zdot = (base_height - self._last_base_height) / max(self.dt, 1e-6)
        self._last_base_height = base_height.clone()

        roll = base_rpy[:, 0]
        pitch = base_rpy[:, 1]
        yaw = base_rpy[:, 2]
        roll_rate = base_ang_vel[:, 0]
        pitch_rate = base_ang_vel[:, 1]
        yaw_rate = base_ang_vel[:, 2]

        # ---- 2. Desired wrench ----
        w_des = torch.zeros(E, 6, device=device)

        # Horizontal velocity tracking
        if self.full_wrench_enable and self.fx_enable:
            # Rotate world-frame velocity error into body frame for Fx
            cos_yaw = torch.cos(yaw)
            sin_yaw = torch.sin(yaw)
            vx_body = cos_yaw * self._base_v[:, 0] + sin_yaw * self._base_v[:, 1]
            vy_body = -sin_yaw * self._base_v[:, 0] + cos_yaw * self._base_v[:, 1]
            self._vx_body = vx_body
            self._vx_cmd = self._vx_cmd  # set externally via set_vx_cmd or env vars
            self._vx_err = self._vx_cmd - vx_body
            w_des[:, 0] = self._fx_gain_mult * self.K_vx * self._vx_err - self.Dx * vx_body
        else:
            w_des[:, 0] = -self.Dx * self._base_v[:, 0]

        if self.full_wrench_enable and self.fy_enable:
            if hasattr(self, '_vy_cmd'):
                vy_body = -sin_yaw * self._base_v[:, 0] + cos_yaw * self._base_v[:, 1]
                w_des[:, 1] = self.K_vy * (self._vy_cmd - vy_body) - self.Dy * vy_body
            else:
                w_des[:, 1] = -self.Dy * self._base_v[:, 1]
        else:
            w_des[:, 1] = -self.Dy * self._base_v[:, 1]

        # Vertical (gravity + height PD)
        w_des[:, 2] = self.total_weight + self.Kz * (self.z_des - base_height) - self.Dz * zdot

        # Roll/pitch PD
        w_des[:, 3] = self.Kroll * (-roll) - self.Droll * roll_rate
        w_des[:, 4] = self.Kpitch * (-pitch) - self.Dpitch * pitch_rate

        # Yaw
        if self.full_wrench_enable and self.mz_enable:
            yaw_err = yaw - self._yaw_des
            yaw_err = torch.atan2(torch.sin(yaw_err), torch.cos(yaw_err))
            w_des[:, 5] = self.K_yaw_hold * yaw_err - self.Dyaw * yaw_rate
        self.wrench_des = w_des

        # Store diagnostics
        self._Fx_des = w_des[:, 0]
        self._Fy_des = w_des[:, 1]

        # ---- 3. Foot positions relative to COM ----
        stance_mask = (contact_coeff > 0.3).float()  # [E, 4]
        foot_3d = foot_pos.reshape(E, 4, 3)          # [E, 4, 3]

        # COM = weighted average of stance foot positions
        com = (stance_mask.unsqueeze(-1) * foot_3d).sum(dim=1)  # [E, 3]
        com = com / stance_mask.sum(dim=1, keepdim=True).clamp(min=1.0)
        r = foot_3d - com.unsqueeze(1)  # [E, 4, 3]

        # ---- 4. Build batched A matrix [E, 6, 12] ----
        # Force variable order: FL(fx,fy,fz), FR(fx,fy,fz), HL(fx,fy,fz), HR(fx,fy,fz)
        A = torch.zeros(E, 6, 12, device=device)

        for leg in range(4):
            c = 3 * leg
            rx, ry, rz = r[:, leg, 0], r[:, leg, 1], r[:, leg, 2]

            # Force contribution: F_body = f_i
            A[:, 0, c+0] = 1.0
            A[:, 1, c+1] = 1.0
            A[:, 2, c+2] = 1.0
            # Moment contribution: M_body = r_i x f_i
            A[:, 3, c+1] = -rz;  A[:, 3, c+2] =  ry   # Mx = -rz*fy + ry*fz
            A[:, 4, c+0] =  rz;  A[:, 4, c+2] = -rx   # My =  rz*fx - rx*fz
            A[:, 5, c+0] = -ry;  A[:, 5, c+1] =  rx   # Mz = -ry*fx + rx*fy

        # ---- 5. Stance mask (12D) and masked A ----
        # Expand 4-leg mask -> 12D: repeat each leg's mask 3 times
        stance_12 = stance_mask.unsqueeze(-1).expand(-1, -1, 3).reshape(E, 12)  # [E, 12]
        swing_12 = 1.0 - stance_12  # [E, 12]

        # Zero out swing leg columns in A
        A_masked = A * stance_12.unsqueeze(1)  # [E, 6, 12]

        # ---- 6. Nominal forces (uniform vertical for stance, zero for swing) ----
        coeff_sum = contact_coeff.sum(dim=1, keepdim=True).clamp(min=0.01)  # [E, 1]
        fz_per_leg = (contact_coeff / coeff_sum) * self.total_weight  # [E, 4]
        f_nom_3d = torch.zeros(E, 4, 3, device=device)
        f_nom_3d[:, :, 2] = fz_per_leg  # vertical only
        f_nom = f_nom_3d.reshape(E, 12)  # [E, 12]

        # ---- 7. Batched damped least squares with load distribution prior ----
        # Strong regularization forces solution close to contact_coeff-weighted f_nom.
        # This naturally unloads swing legs (f_nom=0) and distributes load by gait schedule.
        load_dist_weight = 5e-2   # stance: strong load distribution tracking
        swing_suppress_weight = 1e10  # swing: huge penalty → forces ~0
        reg_per_var = load_dist_weight * stance_12 + swing_suppress_weight * swing_12  # [E, 12]

        # Normal equations: (A^T A + diag(reg)) f = A^T w_des + diag(reg) * f_nom
        AtA = torch.bmm(A_masked.transpose(1, 2), A_masked)  # [E, 12, 12]
        AtA_reg = AtA + torch.diag_embed(reg_per_var)          # [E, 12, 12]
        rhs = (torch.bmm(A_masked.transpose(1, 2), w_des.unsqueeze(-1)).squeeze(-1)
               + reg_per_var * f_nom)                           # [E, 12]

        # Solve all envs in parallel
        f_all = torch.linalg.solve(AtA_reg, rhs)  # [E, 12]

        # ---- 8. Fallback for < 3 stance legs: use uniform ----
        n_stance = stance_mask.sum(dim=1)  # [E]
        fallback = n_stance < 3  # [E] bool

        forces_3d = f_all.reshape(E, 4, 3)

        # ---- 9. Clamp horizontal forces ----
        fh_max = self.horizontal_max_factor * self.total_weight / 4.0
        forces_3d[:, :, 0].clamp_(-fh_max, fh_max)
        forces_3d[:, :, 1].clamp_(-fh_max, fh_max)
        # Clamp vertical: [0, fz_max]
        fz_max = self.fz_max_factor * self.total_weight / 4.0
        forces_3d[:, :, 2].clamp_(0.0, fz_max)

        # ---- 10. Friction cone (vectorized) ----
        fh_norm = torch.sqrt(forces_3d[:, :, 0]**2 + forces_3d[:, :, 1]**2)  # [E, 4]
        fz_safe = forces_3d[:, :, 2].clamp(min=1e-6)
        ratio = fh_norm / (self.friction_mu * fz_safe)  # [E, 4]
        self.friction_ratio = ratio

        # Scale forces that violate friction cone
        exceed = ratio > 1.0  # [E, 4] bool
        scale = torch.where(exceed, 1.0 / ratio.clamp(min=1e-6), torch.ones_like(ratio))
        forces_3d[:, :, 0] *= scale
        forces_3d[:, :, 1] *= scale

        # ---- 11. Apply fallback (uniform vertical) where n_stance < 3 ----
        coeff_all = contact_coeff.clamp(min=0.0)
        coeff_sum_fb = coeff_all.sum(dim=1, keepdim=True).clamp(min=0.01)
        uniform_fz = (coeff_all / coeff_sum_fb) * self.total_weight  # [E, 4]
        fallback_forces = torch.zeros(E, 4, 3, device=device)
        fallback_forces[:, :, 2] = uniform_fz

        fb_mask = fallback.unsqueeze(-1).unsqueeze(-1)  # [E, 1, 1]
        forces_3d = torch.where(fb_mask, fallback_forces, forces_3d)

        # ---- 12. Zero out forces on swing legs (enforce exactly) ----
        forces_3d = forces_3d * stance_mask.unsqueeze(-1)

        self.contact_forces = forces_3d

        # ---- 13. Compute tau_ff = J^T * (-f_i) ----
        self.tau_ff.zero_()
        for leg in range(4):
            J_leg = foot_jac[:, leg, :, :]          # [E, 3, 12]
            f_leg = forces_3d[:, leg, :]             # [E, 3]
            F_robot = -f_leg.unsqueeze(-1)            # [E, 3, 1]
            tau_leg = torch.bmm(J_leg.transpose(1, 2), F_robot).squeeze(-1)  # [E, 12]
            self.tau_ff += tau_leg

        # ---- 14. Actual wrench (diagnostic) ----
        self.wrench_act.zero_()
        for leg in range(4):
            fi = forces_3d[:, leg, :]
            ri = r[:, leg, :]
            self.wrench_act[:, 0] += fi[:, 0]
            self.wrench_act[:, 1] += fi[:, 1]
            self.wrench_act[:, 2] += fi[:, 2]
            self.wrench_act[:, 3] += -ri[:, 2]*fi[:, 1] + ri[:, 1]*fi[:, 2]
            self.wrench_act[:, 4] +=  ri[:, 2]*fi[:, 0] - ri[:, 0]*fi[:, 2]
            self.wrench_act[:, 5] += -ri[:, 1]*fi[:, 0] + ri[:, 0]*fi[:, 1]

        # CoP
        fz_sum = forces_3d[:, :, 2].sum(dim=1).clamp(min=1e-6)
        self.cop[:, 0] = (forces_3d[:, :, 2] * foot_3d[:, :, 0]).sum(dim=1) / fz_sum
        self.cop[:, 1] = (forces_3d[:, :, 2] * foot_3d[:, :, 1]).sum(dim=1) / fz_sum

        return {
            "tau_ff": self.tau_ff,
            "contact_forces": self.contact_forces,
            "wrench_des": self.wrench_des,
            "wrench_act": self.wrench_act,
            "friction_ratio": self.friction_ratio,
            "cop": self.cop,
        }

    # ------------------------------------------------------------------
    # Serial reference implementation (for validation only)
    # ------------------------------------------------------------------
    def compute_serial(
        self,
        base_pos: torch.Tensor,
        base_rpy: torch.Tensor,
        base_ang_vel: torch.Tensor,
        foot_pos: torch.Tensor,
        foot_jac: torch.Tensor,
        contact_coeff: torch.Tensor,
        base_height: torch.Tensor,
    ) -> dict:
        """Original serial compute for validation. Do NOT use in training."""
        E = self.num_envs
        device = self.device

        first = (self._last_base_pos.abs().sum(dim=1) < 1e-6).float()
        self._last_base_pos = torch.where(first.unsqueeze(-1).bool(), base_pos, self._last_base_pos)
        self._last_base_height = torch.where(first.bool(), base_height, self._last_base_height)

        self._base_v = (base_pos - self._last_base_pos) / max(self.dt, 1e-6)
        self._last_base_pos = base_pos.clone()
        zdot = (base_height - self._last_base_height) / max(self.dt, 1e-6)
        self._last_base_height = base_height.clone()

        roll = base_rpy[:, 0]
        pitch = base_rpy[:, 1]
        yaw = base_rpy[:, 2]
        roll_rate = base_ang_vel[:, 0]
        pitch_rate = base_ang_vel[:, 1]
        yaw_rate = base_ang_vel[:, 2]

        w_des = torch.zeros(E, 6, device=device)
        if self.full_wrench_enable and self.fx_enable:
            w_des[:, 0] = -self.Dx * self._base_v[:, 0]
        if self.full_wrench_enable and self.fy_enable:
            w_des[:, 1] = -self.Dy * self._base_v[:, 1]
        w_des[:, 2] = self.total_weight + self.Kz * (self.z_des - base_height) - self.Dz * zdot
        w_des[:, 3] = self.Kroll * (-roll) - self.Droll * roll_rate
        w_des[:, 4] = self.Kpitch * (-pitch) - self.Dpitch * pitch_rate
        if self.full_wrench_enable and self.mz_enable:
            yaw_err = yaw - self._yaw_des
            yaw_err = torch.atan2(torch.sin(yaw_err), torch.cos(yaw_err))
            w_des[:, 5] = self.Kyaw * yaw_err - self.Dyaw * yaw_rate
        self.wrench_des = w_des

        stance_mask = (contact_coeff > 0.3).float()
        com = torch.zeros(E, 3, device=device)
        foot_3d = foot_pos.reshape(E, 4, 3)
        for i in range(4):
            com += stance_mask[:, i:i+1] * foot_3d[:, i, :]
        com = com / stance_mask.sum(dim=1, keepdim=True).clamp(min=1.0)
        r = foot_3d - com.unsqueeze(1)

        num_stance = (contact_coeff > 0.3).sum(dim=1)
        fz_max = self.fz_max_factor * self.total_weight / 4.0
        fh_max = self.horizontal_max_factor * self.total_weight / 4.0

        self.contact_forces.zero_()
        self.tau_ff.zero_()
        self.friction_ratio.zero_()

        for e in range(E):
            n_s = int(num_stance[e].item())
            if n_s < 3:
                coeff = contact_coeff[e]
                total_c = coeff.sum().clamp(min=0.01)
                for i in range(4):
                    self.contact_forces[e, i, 2] = (coeff[i] / total_c) * self.total_weight
                continue

            stance_idx = torch.where(contact_coeff[e] > 0.3)[0]
            n = len(stance_idx)
            A = torch.zeros(6, 3 * n, device=device)
            for j, leg in enumerate(stance_idx):
                rx, ry, rz = r[e, leg, 0], r[e, leg, 1], r[e, leg, 2]
                c = 3 * j
                A[0, c+0] = 1.0; A[1, c+1] = 1.0; A[2, c+2] = 1.0
                A[3, c+1] = -rz; A[3, c+2] =  ry
                A[4, c+0] =  rz; A[4, c+2] = -rx
                A[5, c+0] = -ry; A[5, c+1] =  rx

            f_nom = torch.zeros(3 * n, device=device)
            total_c = contact_coeff[e, stance_idx].sum().clamp(min=0.01)
            for j, leg in enumerate(stance_idx):
                f_nom[3*j+2] = (contact_coeff[e, leg] / total_c).item() * self.total_weight

            AtA = A.T @ A + self.regularization * torch.eye(3*n, device=device)
            Atb = A.T @ w_des[e] + self.regularization * f_nom

            try:
                f = torch.linalg.solve(AtA, Atb)
            except RuntimeError:
                for j, leg in enumerate(stance_idx):
                    self.contact_forces[e, leg, 2] = f_nom[3*j+2]
                continue

            for j, leg in enumerate(stance_idx):
                fx = f[3*j+0].clamp(-fh_max, fh_max)
                fy = f[3*j+1].clamp(-fh_max, fh_max)
                fz = f[3*j+2].clamp(0.0, fz_max)
                fh_norm = torch.sqrt(fx*fx + fy*fy)
                ratio = fh_norm / (self.friction_mu * fz + 1e-6)
                self.friction_ratio[e, leg] = ratio
                if ratio > 1.0:
                    scale = 1.0 / ratio
                    fx *= scale; fy *= scale
                self.contact_forces[e, leg, 0] = fx
                self.contact_forces[e, leg, 1] = fy
                self.contact_forces[e, leg, 2] = fz

        for i in range(4):
            J_i = foot_jac[:, i, :, :]
            f_i = self.contact_forces[:, i, :]
            F_robot = -f_i.unsqueeze(-1)
            tau_leg = torch.bmm(J_i.transpose(1, 2), F_robot).squeeze(-1)
            self.tau_ff += tau_leg

        self.wrench_act.zero_()
        for i in range(4):
            fi = self.contact_forces[:, i, :]
            ri = r[:, i, :]
            self.wrench_act[:, 0] += fi[:, 0]
            self.wrench_act[:, 1] += fi[:, 1]
            self.wrench_act[:, 2] += fi[:, 2]
            self.wrench_act[:, 3] += -ri[:, 2]*fi[:, 1] + ri[:, 1]*fi[:, 2]
            self.wrench_act[:, 4] +=  ri[:, 2]*fi[:, 0] - ri[:, 0]*fi[:, 2]
            self.wrench_act[:, 5] += -ri[:, 1]*fi[:, 0] + ri[:, 0]*fi[:, 1]

        fz_sum = self.contact_forces[:, :, 2].sum(dim=1).clamp(min=1e-6)
        self.cop[:, 0] = (self.contact_forces[:, :, 2] * foot_3d[:, :, 0]).sum(dim=1) / fz_sum
        self.cop[:, 1] = (self.contact_forces[:, :, 2] * foot_3d[:, :, 1]).sum(dim=1) / fz_sum

        return {
            "tau_ff": self.tau_ff,
            "contact_forces": self.contact_forces,
            "wrench_des": self.wrench_des,
            "wrench_act": self.wrench_act,
            "friction_ratio": self.friction_ratio,
            "cop": self.cop,
        }

    def reset(self, env_ids: torch.Tensor):
        """Reset state for specified envs."""
        self._last_base_height[env_ids] = 0.0
        self._last_base_pos[env_ids] = 0.0
        self._base_v[env_ids] = 0.0
        self._yaw_des_set[env_ids] = False
