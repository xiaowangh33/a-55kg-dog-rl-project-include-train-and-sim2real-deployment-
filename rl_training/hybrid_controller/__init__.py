"""Hybrid controller for Mydog RL training.

Gait schedule + 6D wrench stance + nominal small-step trajectory + RL joint residual.
"""

from .gait_scheduler import GaitScheduler
from .nominal_gait import NominalGait
from .wrench_allocator import WrenchAllocator
from .jacobian import compute_foot_positions, compute_foot_jacobians
from .hybrid_action import hybrid_action_mix
from .hybrid_mdp import (
    apply_hybrid_action,
    reset_hybrid_controller,
    hybrid_contact_coeff,
    hybrid_swing_phase,
    hybrid_gait_phase,
    hybrid_foot_positions,
    hybrid_tau_ff_small,
    hybrid_friction_cone_violation,
    hybrid_foot_clearance,
    hybrid_contact_schedule_consistency,
)

__all__ = [
    "GaitScheduler",
    "NominalGait",
    "WrenchAllocator",
    "compute_foot_positions",
    "compute_foot_jacobians",
    "hybrid_action_mix",
    "apply_hybrid_action",
    "reset_hybrid_controller",
    "hybrid_contact_coeff",
    "hybrid_swing_phase",
    "hybrid_gait_phase",
    "hybrid_foot_positions",
    "hybrid_tau_ff_small",
    "hybrid_friction_cone_violation",
    "hybrid_foot_clearance",
    "hybrid_contact_schedule_consistency",
]
