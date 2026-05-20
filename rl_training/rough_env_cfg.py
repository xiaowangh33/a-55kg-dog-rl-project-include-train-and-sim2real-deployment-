# Copyright (c) 2025 Deep Robotics
# SPDX-License-Identifier: BSD 3-Clause

# Copyright (c) 2024-2025 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

import math
import torch
from collections.abc import Sequence
from typing import TYPE_CHECKING

from isaaclab.utils import configclass
from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg

from rl_training.tasks.manager_based.locomotion.velocity.velocity_env_cfg import LocomotionVelocityRoughEnvCfg
from rl_training.assets.deeprobotics import DEEPROBOTICS_Mydog_CFG  # isort: skip

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv

# ── Iteration → stage mapping for curriculum ──
# Stage A: 0–300 iters    Stage B: 300–1200    Stage C: 1200+
_STAGE_ITERS  = [0,     300,    1200]
_NUM_ENVS     = 4096
_NUM_STEPS    = 24       # num_steps_per_env
_STEPS_PER_ITER = _NUM_ENVS * _NUM_STEPS  # 98304


def _get_stage(common_step_counter: int) -> int:
    iters = common_step_counter // _STEPS_PER_ITER
    if iters < _STAGE_ITERS[1]:
        return 0  # A
    elif iters < _STAGE_ITERS[2]:
        return 1  # B
    else:
        return 2  # C


# ── Per-stage command ranges ──
_STAGE_CMD_RANGES = {
    0: dict(lin_vel_x=(-0.05, 0.15), lin_vel_y=(-0.03, 0.03), ang_vel_z=(-0.10, 0.10)),
    1: dict(lin_vel_x=(-0.05, 0.30), lin_vel_y=(-0.08, 0.08), ang_vel_z=(-0.20, 0.20)),
    2: dict(lin_vel_x=(-0.10, 0.45), lin_vel_y=(-0.12, 0.12), ang_vel_z=(-0.30, 0.30)),
}


def command_by_stage(
    env: "ManagerBasedRLEnv",
    env_ids: Sequence[int],
    reward_term_name: str,
    range_multiplier: Sequence[float] = (0.1, 1.0),
) -> None:
    """Curriculum: set command ranges + reward/event configs based on training stage.

    Only applies config changes at mass-reset boundaries (all envs reset at once:
    startup or terrain-level episode boundaries) to avoid corrupting in-flight envs.
    """
    stage = _get_stage(env.common_step_counter)
    ranges = env.command_manager.get_term("base_velocity").cfg.ranges

    # Only change global config at safe boundaries (startup or full-episode-cycle reset)
    is_mass_reset = (env.common_step_counter == 0 or
                     len(env_ids) >= env.num_envs * 0.95)

    if env.common_step_counter == 0 or env.common_step_counter % env.max_episode_length == 0:
        r = _STAGE_CMD_RANGES[stage]
        ranges.lin_vel_x = r["lin_vel_x"]
        ranges.lin_vel_y = r["lin_vel_y"]
        ranges.ang_vel_z = r["ang_vel_z"]

    if is_mass_reset:
        _apply_stage_config(env, stage)

    return torch.tensor(ranges.lin_vel_x[1], device=env.device)


def _apply_stage_config(env: "ManagerBasedRLEnv", stage: int):
    """Update stage-dependent reward weights and event pose ranges (global config)."""
    cfg = env.cfg
    rew = cfg.rewards

    if stage == 0:  # ── Stage A: standing stability only ──
        rew.feet_air_time.weight = 0.0
        rew.feet_air_time_variance.weight = 0.0
        rew.feet_contact.weight = 0.0
        rew.feet_height.weight = 0.0
        rew.feet_height_body.weight = 0.0
        rew.contact_forces.weight = 0.0
        rew.joint_mirror.weight = 0.0
        rew.track_lin_vel_xy_exp.weight = 0.3
        rew.track_ang_vel_z_exp.weight = 0.1
        cfg.events.randomize_reset_base.params["pose_range"]["roll"] = (-0.03, 0.03)
        cfg.events.randomize_reset_base.params["pose_range"]["pitch"] = (-0.03, 0.03)
        cfg.events.randomize_reset_base.params["pose_range"]["yaw"] = (-0.2, 0.2)

    elif stage == 1:  # ── Stage B: small walk, crawl-like ──
        rew.feet_air_time.weight = 0.15
        rew.feet_air_time_variance.weight = -0.15
        rew.feet_contact.weight = -0.05
        rew.feet_contact.params["expect_contact_num"] = 3
        rew.feet_height.weight = -0.05
        rew.feet_height_body.weight = -0.5
        rew.joint_mirror.weight = -0.1
        rew.track_lin_vel_xy_exp.weight = 1.0
        rew.track_ang_vel_z_exp.weight = 0.3
        cfg.events.randomize_reset_base.params["pose_range"]["roll"] = (-0.06, 0.06)
        cfg.events.randomize_reset_base.params["pose_range"]["pitch"] = (-0.06, 0.06)
        cfg.events.randomize_reset_base.params["pose_range"]["yaw"] = (-0.8, 0.8)

    else:  # ── Stage C: small steady walk ──
        rew.feet_air_time.weight = 0.3
        rew.feet_air_time_variance.weight = -0.3
        rew.feet_contact.weight = -0.1
        rew.feet_contact.params["expect_contact_num"] = 3
        rew.feet_height.weight = -0.08
        rew.feet_height_body.weight = -1.0
        rew.joint_mirror.weight = -0.15
        rew.track_lin_vel_xy_exp.weight = 1.5
        rew.track_ang_vel_z_exp.weight = 0.5
        rew.contact_forces.weight = -1e-4
        cfg.events.randomize_reset_base.params["pose_range"]["roll"] = (-0.10, 0.10)
        cfg.events.randomize_reset_base.params["pose_range"]["pitch"] = (-0.10, 0.10)
        cfg.events.randomize_reset_base.params["pose_range"]["yaw"] = (-3.14, 3.14)


@configclass
class DeeproboticsMydogRoughEnvCfg(LocomotionVelocityRoughEnvCfg):
    base_link_name = "TORSO"
    foot_link_name = ".*_FOOT"
    # fmt: off
    joint_names = [
        "FL_HipX_joint", "FL_HipY_joint", "FL_Knee_joint",
        "FR_HipX_joint", "FR_HipY_joint", "FR_Knee_joint",
        "HL_HipX_joint", "HL_HipY_joint", "HL_Knee_joint",
        "HR_HipX_joint", "HR_HipY_joint", "HR_Knee_joint",
    ]

    link_names = [
       'TORSO',
       'FL_HIP', 'FR_HIP', 'HL_HIP', 'HR_HIP',
       'FL_THIGH', 'FR_THIGH', 'HL_THIGH', 'HR_THIGH',
       'FL_SHANK', 'FR_SHANK', 'HL_SHANK', 'HR_SHANK',
       'FL_FOOT', 'FR_FOOT', 'HL_FOOT', 'HR_FOOT',
    ]
    # fmt: on

    def __post_init__(self):
        super().__post_init__()

        # ── Scene ──
        self.scene.robot = DEEPROBOTICS_Mydog_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.scene.height_scanner.prim_path = "{ENV_REGEX_NS}/Robot/" + self.base_link_name
        self.scene.height_scanner_base.prim_path = "{ENV_REGEX_NS}/Robot/" + self.base_link_name
        self.scene.height_scanner.pattern_cfg.resolution = 0.07

        # ── Observations ──
        self.observations.policy.base_lin_vel = None
        self.observations.policy.height_scan = None
        self.observations.policy.base_ang_vel.scale = 0.25
        self.observations.policy.joint_pos.scale = 1.0
        self.observations.policy.joint_vel.scale = 0.05
        self.observations.policy.joint_pos.params["asset_cfg"].joint_names = self.joint_names
        self.observations.policy.joint_vel.params["asset_cfg"].joint_names = self.joint_names

        # ── Actions: conservative, no wild leg fling ──
        self.actions.joint_pos.scale = {".*_HipX_joint": 0.06, ".*_HipY_joint": 0.12, ".*_Knee_joint": 0.12}
        self.actions.joint_pos.clip = {".*": (-1.0, 1.0)}
        self.actions.joint_pos.joint_names = self.joint_names

        # ── Events: tight reset for stage A (curriculum loosens it) ──
        self.events.randomize_reset_base.params = {
            "pose_range": {
                "x": (-0.3, 0.3), "y": (-0.3, 0.3), "z": (0.0, 0.0),
                "roll": (-0.03, 0.03), "pitch": (-0.03, 0.03), "yaw": (-0.2, 0.2),
            },
            "velocity_range": {
                "x": (-0.03, 0.03), "y": (-0.03, 0.03), "z": (-0.03, 0.03),
                "roll": (-0.02, 0.02), "pitch": (-0.02, 0.02), "yaw": (0.0, 0.0),
            },
        }
        self.events.randomize_rigid_body_mass.params["asset_cfg"].body_names = self.link_names
        self.events.randomize_com_positions.params["asset_cfg"].body_names = self.base_link_name
        self.events.randomize_rigid_body_inertia = None
        self.events.randomize_apply_external_force_torque = None
        self.events.randomize_push_robot = None
        self.events.randomize_actuator_gains.params["asset_cfg"].joint_names = self.joint_names

        # ── Terrain: flat plane for standing/small-walk learning ──
        self.scene.terrain.terrain_type = "plane"
        self.scene.terrain.terrain_generator = None

        # ═══════════════════════════════════════════════════════
        # REWARDS — positive-forward structure for 55kg mydog
        # ═══════════════════════════════════════════════════════

        # ── + alive: positive every step ──
        self.rewards.is_terminated.weight = -20.0  # big penalty for dying

        # ── Disable parent reward terms with empty/unresolved regex ──
        self.rewards.body_lin_acc_l2 = None
        self.rewards.wheel_vel_penalty = None
        self.rewards.joint_pos_penalty = None
        self.rewards.feet_stumble = None
        self.rewards.feet_contact_without_cmd = None
        self.rewards.feet_distance_y_exp = None
        self.rewards.feet_distance_xy_exp = None
        self.rewards.upward = None
        self.rewards.joint_pos_limits = None
        self.rewards.joint_vel_limits = None
        self.rewards.joint_vel_l2 = None
        self.rewards.action_mirror = None
        self.rewards.action_sync = None
        self.rewards.feet_gait = None

        # ── + height: exp reward encouraging base at 0.38m ──
        self.rewards.base_height_l2.weight = -3.0
        self.rewards.base_height_l2.params["target_height"] = 0.38
        self.rewards.base_height_l2.params["asset_cfg"].body_names = [self.base_link_name]

        # ── + orientation: keep flat ──
        self.rewards.flat_orientation_l2.weight = -2.0

        # ── velocity stability ──
        self.rewards.lin_vel_z_l2.weight = -1.0
        self.rewards.ang_vel_xy_l2.weight = -0.15

        # ── foot/contact (light in stage A, curriculum increases later) ──
        self.rewards.feet_slide.weight = -0.03
        self.rewards.feet_slide.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_slide.params["asset_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_height_body.weight = -1.0
        self.rewards.feet_height_body.params["target_height"] = -0.38
        self.rewards.feet_height_body.params["asset_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_height.weight = -0.05
        self.rewards.feet_height.params["asset_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_height.params["target_height"] = 0.05
        self.rewards.contact_forces.weight = 0.0
        self.rewards.contact_forces.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.undesired_contacts.weight = -0.5
        self.rewards.undesired_contacts.params["sensor_cfg"].body_names = [f"^(?!.*{self.foot_link_name}).*"]

        # ── gait (disabled in stage A, curriculum enables) ──
        self.rewards.feet_air_time.weight = 0.0
        self.rewards.feet_air_time.params["threshold"] = 0.4
        self.rewards.feet_air_time.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_air_time_variance.weight = 0.0
        self.rewards.feet_air_time_variance.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_contact.weight = 0.0
        self.rewards.feet_contact.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_contact.params["command_name"] = "base_velocity"
        self.rewards.feet_contact.params["expect_contact_num"] = 4

        # ── symmetry (light) ──
        self.rewards.joint_mirror.weight = 0.0
        self.rewards.joint_mirror.params["mirror_joints"] = [["FL.*", "FR.*"], ["HL.*", "HR.*"]]

        # ── tracking (light in stage A) ──
        self.rewards.track_lin_vel_xy_exp.weight = 0.3
        self.rewards.track_ang_vel_z_exp.weight = 0.1

        # ── standing (light — don't fight small walk) ──
        self.rewards.stand_still.weight = -0.15
        self.rewards.stand_still.params["asset_cfg"].joint_names = self.joint_names
        self.rewards.stand_still.params["command_threshold"] = 0.05

        # ── smoothness (keep light, don't lock legs) ──
        self.rewards.action_rate_l2.weight = -0.01
        self.rewards.joint_torques_l2.weight = -1e-6
        self.rewards.joint_acc_l2.weight = -1e-8
        self.rewards.joint_power.weight = -1e-6
        self.rewards.joint_deviation_l1.weight = -0.15
        self.rewards.joint_deviation_l1.params["asset_cfg"].joint_names = [".*HipX.*"]
        self.rewards.create_joint_deviation_l1_rewterm("joint_deviation_hipy", -0.08, [".*HipY.*"])
        self.rewards.applied_torque_limits.weight = -1e-4
        self.rewards.applied_torque_limits.params["asset_cfg"].joint_names = self.joint_names

        # NOTE: do NOT call disable_zero_weight_rewards() — the curriculum
        # _apply_stage_config() re-enables zero-weight rewards at later stages.

        # ── Terminations ──
        self.terminations.illegal_contact = None

        # ── Curriculum: disable terrain levels, NO custom command curriculum ──
        self.curriculum.terrain_levels = None
        self.curriculum.command_levels = None

        # ── Commands: standard Isaac Lab velocity commands ──
        # Small initial ranges — can expand later
        self.commands.base_velocity.ranges.lin_vel_x = (-0.2, 0.5)
        self.commands.base_velocity.ranges.lin_vel_y = (-0.15, 0.15)
        self.commands.base_velocity.ranges.ang_vel_z = (-0.3, 0.3)
