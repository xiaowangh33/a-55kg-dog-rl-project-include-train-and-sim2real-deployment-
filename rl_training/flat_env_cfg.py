# Copyright (c) 2025 Deep Robotics
# SPDX-License-Identifier: BSD 3-Clause

# Copyright (c) 2024-2025 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

from isaaclab.utils import configclass

from .rough_env_cfg import DeeproboticsMydogRoughEnvCfg


@configclass
class DeeproboticsMydogFlatEnvCfg(DeeproboticsMydogRoughEnvCfg):
    def __post_init__(self):
        # post init of parent
        super().__post_init__()

        # change terrain to flat
        self.scene.terrain.terrain_type = "plane"
        self.scene.terrain.terrain_generator = None
        # no height scan
        self.observations.policy.height_scan = None
        # no terrain curriculum
        self.curriculum.terrain_levels = None

        # ── Stage 0: standing only, zero velocity commands ──
        self.commands.base_velocity.ranges.lin_vel_x = (0.0, 0.0)
        self.commands.base_velocity.ranges.lin_vel_y = (0.0, 0.0)
        self.commands.base_velocity.ranges.ang_vel_z = (0.0, 0.0)

        # standing doesn't need gait/symmetry rewards yet
        self.rewards.feet_air_time.weight = 0.0
        self.rewards.feet_air_time_variance.weight = 0.0
        self.rewards.feet_contact.weight = 0.0
        self.rewards.track_lin_vel_xy_exp.weight = 0.0
        self.rewards.track_ang_vel_z_exp.weight = 0.0

        # reduce domain rand for easier standing learning
        self.events.randomize_reset_base.params["pose_range"]["roll"] = (-0.05, 0.05)
        self.events.randomize_reset_base.params["pose_range"]["pitch"] = (-0.05, 0.05)
        self.events.randomize_reset_base.params["pose_range"]["yaw"] = (-0.5, 0.5)

        # If the weight of rewards is 0, set rewards to None
        if self.__class__.__name__ == "DeeproboticsMydogFlatEnvCfg":
            self.disable_zero_weight_rewards()
