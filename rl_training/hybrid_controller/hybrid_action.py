"""Hybrid action mixer: combines nominal gait with RL residual.

q_des_final = q_nominal + swing_weight * scale_swing * action
                         + stance_weight * scale_stance * action

Isaac joint order: HipX(FL,FR,HL,HR), HipY(FL,FR,HL,HR), Knee(FL,FR,HL,HR)
Per-leg contact_coeff (internal: FL,FR,HL,HR) → joint expansion:
  indices [0,1,2,3, 0,1,2,3, 0,1,2,3]
"""

import torch

# Leg (FL=0,FR=1,HL=2,HR=3) → Isaac joint index expansion
# HipX(FL,FR,HL,HR) → HipY(FL,FR,HL,HR) → Knee(FL,FR,HL,HR)
_LEG_TO_JOINT = torch.tensor([0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3], dtype=torch.long)


def hybrid_action_mix(
    action: torch.Tensor,                # (E, 12) raw RL action
    q_nominal: torch.Tensor,             # (E, 12) nominal joint targets
    contact_coeff_internal: torch.Tensor, # (E, 4) internal order FL,FR,HL,HR
    action_scale_swing: float = 0.05,
    action_scale_stance: float = 0.005,
    action_clip: float = 1.5,
) -> torch.Tensor:
    """Mix RL action as residual on top of nominal gait. Returns q_des_final: (E, 12)."""
    device = action.device

    action = action.clamp(-action_clip, action_clip)

    sw = 1.0 - contact_coeff_internal  # (E, 4) swing weight
    st = contact_coeff_internal         # (E, 4) stance weight

    # Expand to Isaac joint order
    idx = _LEG_TO_JOINT.to(device)
    sw_joint = sw[:, idx]   # (E, 12) HipX(4 legs), HipY(4 legs), Knee(4 legs)
    st_joint = st[:, idx]

    residual = (sw_joint * action_scale_swing + st_joint * action_scale_stance) * action
    q_des = q_nominal + residual

    return q_des
