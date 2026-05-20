"""Gait scheduler: crawl gait, one leg at a time.

Per-leg state machine: WAIT → UNLOAD → SWING → RELOAD → WAIT.
Init hold: all legs WAIT (contact=1) for init_hold_time seconds.
Then legs cycle in sequence: FR→HL→FL→HR.

All tensors batched over num_envs.
"""

import torch


def _smoothstep(t: torch.Tensor) -> torch.Tensor:
    s = t.clamp(0.0, 1.0)
    return 3.0 * s * s - 2.0 * s * s * s


# Leg phases
class LegState:
    WAIT   = 0  # fully loaded, waiting for turn
    UNLOAD = 1  # ramping contact 1→0
    SWING  = 2  # foot in air, contact=0
    RELOAD = 3  # ramping contact 0→1


class GaitScheduler:
    """Crawl gait: FR→HL→FL→HR, one swing leg at a time."""

    # gait (FR=0,FL=1,HR=2,HL=3) → internal (FL=0,FR=1,HL=2,HR=3)
    GAIT_TO_INTERNAL = torch.tensor([1, 0, 3, 2], dtype=torch.long)

    def __init__(
        self,
        num_envs: int,
        device: str = "cuda:0",
        cycle_time: float = 4.0,
        swing_time: float = 0.7,
        stance_hold_time: float = 0.3,
        ramp_time: float = 0.2,
        init_hold_time: float = 1.0,
        leg_sequence: tuple = (0, 2, 1, 3),
        dt: float = 0.02,
    ):
        self.num_envs = num_envs
        self.device = device
        self.swing_time = swing_time
        self.stance_hold_time = stance_hold_time
        self.ramp_time = ramp_time
        self.init_hold_time = init_hold_time
        self.leg_sequence = list(leg_sequence)
        self.dt = dt
        self.n_legs = 4

        # Timing state
        self.elapsed = torch.zeros(num_envs, device=device)       # total elapsed since reset
        self.leg_seq_idx = torch.zeros(num_envs, dtype=torch.long, device=device)  # which leg in sequence
        self.leg_timer = torch.zeros(num_envs, device=device)     # timer within current leg phase
        self.leg_state = torch.full((num_envs,), LegState.WAIT, dtype=torch.long, device=device)

        # Outputs
        self.swing_phase = torch.zeros(num_envs, 4, device=device)     # [0,1] during swing
        self.contact_coeff = torch.ones(num_envs, 4, device=device)    # [0,1]
        self.current_swing_leg = -torch.ones(num_envs, dtype=torch.long, device=device)

        # Per-leg phase tracking
        self._leg_phase = torch.zeros(num_envs, 4, device=device)      # timer per leg per env
        self._leg_state = torch.full((num_envs, 4), LegState.WAIT, dtype=torch.long, device=device)

    def step(self) -> dict:
        self.elapsed += self.dt
        E, Dev = self.num_envs, self.device

        # ── Gait sequence state machine ──
        # Advance global sequence timer
        self.leg_timer += self.dt

        # Determine which leg we're on
        self.leg_seq_idx = ((self.elapsed - self.init_hold_time) / (self.swing_time + self.stance_hold_time)).long().clamp(min=0)
        in_init = self.elapsed < self.init_hold_time

        # Global leg state
        self.leg_state[:] = LegState.WAIT
        self.current_swing_leg[:] = -1

        # Time within the current leg's slot (defined globally, used in per-leg loop)
        slot_time = (self.elapsed - self.init_hold_time) % (self.swing_time + self.stance_hold_time)

        if not in_init.any():
            in_unload_global = slot_time < self.ramp_time
            # SWING phase
            in_swing_global = (slot_time >= self.ramp_time) & (slot_time < self.ramp_time + self.swing_time)
            # RELOAD phase
            in_reload_global = (slot_time >= self.ramp_time + self.swing_time) & (slot_time < self.ramp_time + self.swing_time + self.ramp_time)

            self.leg_state = torch.where(in_unload_global, LegState.UNLOAD,
                           torch.where(in_swing_global, LegState.SWING,
                           torch.where(in_reload_global, LegState.RELOAD,
                           LegState.WAIT)))

            # Current swing leg
            seq_idx = self.leg_seq_idx.clamp(max=self.n_legs - 1)
            for i, leg in enumerate(self.leg_sequence):
                self.current_swing_leg = torch.where(
                    seq_idx % self.n_legs == i,
                    torch.full_like(self.current_swing_leg, leg),
                    self.current_swing_leg)

        # ── Per-leg update ──
        for gait_idx in range(self.n_legs):
            is_swing_leg = self.current_swing_leg == gait_idx
            is_current = is_swing_leg

            # Default: stance (full contact, no swing phase)
            sw_phase = torch.zeros(E, device=Dev)
            contact = torch.ones(E, device=Dev)

            # UNLOAD: contact 1→0
            unload_active = is_current & (self.leg_state == LegState.UNLOAD)
            unload_t = slot_time / max(self.ramp_time, 1e-6)
            contact = torch.where(unload_active, 1.0 - _smoothstep(unload_t), contact)

            # SWING: contact=0, swing_phase [0,1]
            swing_active = is_current & (self.leg_state == LegState.SWING)
            swing_t = (slot_time - self.ramp_time) / max(self.swing_time, 1e-6)
            contact = torch.where(swing_active, torch.zeros_like(contact), contact)
            sw_phase = torch.where(swing_active, swing_t.clamp(0.0, 1.0), sw_phase)

            # RELOAD: contact 0→1
            reload_active = is_current & (self.leg_state == LegState.RELOAD)
            reload_t = (slot_time - self.ramp_time - self.swing_time) / max(self.ramp_time, 1e-6)
            contact = torch.where(reload_active, _smoothstep(reload_t), contact)

            self.contact_coeff[:, gait_idx] = contact
            self.swing_phase[:, gait_idx] = sw_phase

        # ── Init hold: override all to full contact ──
        for gait_idx in range(self.n_legs):
            self.contact_coeff[in_init, gait_idx] = 1.0
            self.swing_phase[in_init, gait_idx] = 0.0
        self.current_swing_leg[in_init] = -1

        return {
            "contact_coeff": self.contact_coeff,
            "swing_phase": self.swing_phase,
            "current_swing_leg": self.current_swing_leg,
            "gait_phase": self.elapsed,  # total elapsed time (for obs)
        }

    def reset(self, env_ids: torch.Tensor):
        self.elapsed[env_ids] = torch.rand(len(env_ids), device=self.device) * 0.03
        self.leg_timer[env_ids] = 0.0
        self.leg_seq_idx[env_ids] = 0
        self.leg_state[env_ids] = LegState.WAIT
        self.swing_phase[env_ids] = 0.0
        self.contact_coeff[env_ids] = 1.0
        self.current_swing_leg[env_ids] = -1
