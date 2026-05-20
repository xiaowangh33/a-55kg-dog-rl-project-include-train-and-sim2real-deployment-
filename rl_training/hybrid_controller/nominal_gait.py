"""Nominal small-step gait trajectory generator.

Generates q_nominal (12-D joint position targets) based on gait phase.
Swing legs follow a sinusoidal foot-space trajectory (z-only for v1),
mapped to joint space via analytic FK/IK.
Stance legs hold the default standing pose.

All tensors batched over num_envs.
"""

import torch
import math


class NominalGait:
    """Generates q_nominal for crawl gait: swing leg follows sinusoidal z-trajectory,
    stance legs hold default standing joint positions."""

    # Default standing joint positions (Isaac order: FL, FR, HL, HR)
    DEFAULT_STANCE = torch.tensor([
        0.0, -1.46, 1.34,   # FL: HipX, HipY, Knee
        0.0, -1.46, 1.34,   # FR: HipX, HipY, Knee
        0.0, -1.46, 1.34,   # HL: HipX, HipY, Knee
        0.0, -1.46, 1.34,   # HR: HipX, HipY, Knee
    ])

    # Gait index → joint internal index
    # gait: FR=0, FL=1, HR=2, HL=3
    # internal: FL=0, FR=1, HL=2, HR=3
    GAIT_TO_INTERNAL = torch.tensor([1, 0, 3, 2], dtype=torch.long)

    def __init__(
        self,
        num_envs: int,
        device: str = "cuda:0",
        L1: float = 0.33,
        L2: float = 0.331,
        swing_height: float = 0.02,
        step_length: float = 0.0,  # v1: 0 = step in place
        dt: float = 0.02,
    ):
        self.num_envs = num_envs
        self.device = device
        self.L1 = L1
        self.L2 = L2
        self.swing_height = swing_height
        self.step_length = step_length
        self.dt = dt

        self.default_stance = self.DEFAULT_STANCE.to(device).unsqueeze(0).expand(num_envs, -1)

        # Track foot z at swing start for each leg (per env)
        self._swing_start_z = torch.zeros(num_envs, 4, device=device)  # internal order
        self._swing_ref_hip = torch.zeros(num_envs, 4, device=device)  # internal order

    def compute(self, swing_phase_gait: torch.Tensor, contact_coeff_gait: torch.Tensor,
                current_swing_leg: torch.Tensor,
                joint_pos: torch.Tensor) -> torch.Tensor:
        """Generate q_nominal (E, 12).

        Args:
            swing_phase_gait: (E, 4) swing phase [0,1] in GAIT order (FR,FL,HR,HL)
            contact_coeff_gait: (E, 4) contact coeff in GAIT order
            current_swing_leg: (E,) current swing leg in GAIT index
            joint_pos: (E, 12) actual joint positions in ISAAC order
        Returns:
            q_nominal: (E, 12) desired joint positions
        """
        E = self.num_envs
        device = self.device

        # Start from default stance
        q_nom = self.default_stance.clone()  # (E, 12) Isaac order

        # Convert gait order → internal (joint) order
        # swing_phase_gait: (E, 4) [FR, FL, HR, HL]
        # internal: (E, 4) [FL, FR, HL, HR]
        swing_phase_int = swing_phase_gait[:, self.GAIT_TO_INTERNAL]
        contact_coeff_int = contact_coeff_gait[:, self.GAIT_TO_INTERNAL]

        for gait_idx in range(4):
            internal_idx = int(self.GAIT_TO_INTERNAL[gait_idx])  # 0=FL, 1=FR, 2=HL, 3=HR
            joint_base = internal_idx * 3
            sw = swing_phase_int[:, internal_idx]  # (E,)

            # Compute foot z target for swing legs
            # During swing: sinusoidal lift
            in_swing = sw > 0.01  # (E,)
            if in_swing.any():
                # Track start z when swing begins (or on first call with uninitialized state)
                swing_start = sw < 0.05
                uninitialized = self._swing_start_z[:, internal_idx].abs() < 1e-6
                for e in range(E):
                    if (swing_start[e].item() or uninitialized[e].item()) and sw[e].item() < 0.3:
                        hip = joint_pos[e, joint_base + 1].item()
                        knee = joint_pos[e, joint_base + 2].item()
                        tk = hip + knee
                        z = -self.L1 * math.cos(hip) - self.L2 * math.cos(tk)
                        self._swing_start_z[e, internal_idx] = z
                        self._swing_ref_hip[e, internal_idx] = hip

                # Target foot z = start_z + swing_height * sin(pi * phase)
                ref_hip = self._swing_ref_hip[:, internal_idx]
                start_z = self._swing_start_z[:, internal_idx]
                target_z = start_z + self.swing_height * torch.sin(math.pi * sw)

                # Analytic IK: given ref_hip, find knee angle for target_z
                # foot_z = -L1*cos(qh) - L2*cos(qh+qk)
                # cos(qh+qk) = (-target_z - L1*cos(qh)) / L2
                cos_tk = (-target_z - self.L1 * torch.cos(ref_hip)) / self.L2
                cos_tk = cos_tk.clamp(-1.0, 1.0)
                tk_abs = torch.acos(cos_tk)  # [0, pi]

                # Choose knee solution nearest to current (straighten for lift)
                current_tk = ref_hip + joint_pos[:, joint_base + 2]
                tk_pos = tk_abs
                tk_neg = -tk_abs
                use_neg = (tk_neg - current_tk).abs() < (tk_pos - current_tk).abs()
                tk = torch.where(use_neg, tk_neg, tk_pos)
                target_knee = tk - ref_hip
                target_knee = target_knee.clamp(0.2, 2.8)

                # Apply to swing legs only
                q_nom[:, joint_base + 1] = torch.where(in_swing, ref_hip, q_nom[:, joint_base + 1])
                q_nom[:, joint_base + 2] = torch.where(in_swing, target_knee, q_nom[:, joint_base + 2])

        return q_nom

    def reset(self, env_ids: torch.Tensor):
        self._swing_start_z[env_ids] = 0.0
        self._swing_ref_hip[env_ids] = 0.0
