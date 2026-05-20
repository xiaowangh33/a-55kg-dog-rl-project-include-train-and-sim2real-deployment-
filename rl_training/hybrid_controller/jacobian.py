"""Analytic foot Jacobians for Mydog in PyTorch (batched).

Isaac joint order: HipX(FL,FR,HL,HR), HipY(FL,FR,HL,HR), Knee(FL,FR,HL,HR)
  idx  0: FL_HipX,  1: FR_HipX,  2: HL_HipX,  3: HR_HipX
  idx  4: FL_HipY,  5: FR_HipY,  6: HL_HipY,  7: HR_HipY
  idx  8: FL_Knee,  9: FR_Knee, 10: HL_Knee, 11: HR_Knee

Leg mapping: FL=0, FR=1, HL=2, HR=3
  FL: HipX=0, HipY=4, Knee=8
  FR: HipX=1, HipY=5, Knee=9
  HL: HipX=2, HipY=6, Knee=10
  HR: HipX=3, HipY=7, Knee=11
"""

import torch
import math


_HIP_X = torch.tensor([0.255, 0.255, -0.235, -0.235])
_HIP_Y = torch.tensor([0.099, -0.091, 0.099, -0.091])
_HIP_Z = torch.tensor([-0.013, -0.013, -0.013, -0.013])


def compute_foot_positions(
    joint_pos: torch.Tensor,  # (E, 12) Isaac order
    L1: float = 0.33,
    L2: float = 0.331,
) -> torch.Tensor:
    """Foot positions in body frame. Returns: (E, 12) = [FL_xyz, FR_xyz, HL_xyz, HR_xyz]."""
    E = joint_pos.shape[0]
    device = joint_pos.device
    fp = torch.zeros(E, 12, device=device)

    for leg in range(4):
        hx_i = _HIP_X[leg]; hy_i = _HIP_Y[leg]; hz_i = _HIP_Z[leg]
        q_hy = joint_pos[:, 4 + leg]   # HipY
        q_kn = joint_pos[:, 8 + leg]   # Knee
        t_hy_kn = q_hy + q_kn

        b = leg * 3  # output: FL(0-2), FR(3-5), HL(6-8), HR(9-11)
        fp[:, b + 0] = hx_i + L1 * torch.sin(q_hy) + L2 * torch.sin(t_hy_kn)
        fp[:, b + 1] = hy_i
        fp[:, b + 2] = hz_i - L1 * torch.cos(q_hy) - L2 * torch.cos(t_hy_kn)

    return fp


def compute_foot_jacobians(
    joint_pos: torch.Tensor,  # (E, 12) Isaac order
    L1: float = 0.33,
    L2: float = 0.331,
) -> torch.Tensor:
    """Per-leg 3×12 translational Jacobian in body frame.

    Returns: (E, 4, 3, 12)
      dim 1: leg 0=FL, 1=FR, 2=HL, 3=HR
      dim 2: 3 rows [∂x/∂q, ∂y/∂q, ∂z/∂q]
      dim 3: 12 columns in ISAAC ORDER
    """
    E = joint_pos.shape[0]
    device = joint_pos.device
    J = torch.zeros(E, 4, 3, 12, device=device)

    for leg in range(4):
        q_hy = joint_pos[:, 4 + leg]   # HipY index
        q_kn = joint_pos[:, 8 + leg]   # Knee index
        t_hy_kn = q_hy + q_kn

        # Row 0: ∂x/∂q
        J[:, leg, 0, 4 + leg] = L1 * torch.cos(q_hy) + L2 * torch.cos(t_hy_kn)  # HipY
        J[:, leg, 0, 8 + leg] = L2 * torch.cos(t_hy_kn)                         # Knee
        # Row 1: ∂y/∂q — only HipX (idx = leg)
        J[:, leg, 1, leg] = 1.0
        # Row 2: ∂z/∂q
        J[:, leg, 2, 4 + leg] = L1 * torch.sin(q_hy) + L2 * torch.sin(t_hy_kn)  # HipY
        J[:, leg, 2, 8 + leg] = L2 * torch.sin(t_hy_kn)                         # Knee

    return J
