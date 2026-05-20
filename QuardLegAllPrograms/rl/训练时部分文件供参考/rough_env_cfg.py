# Copyright (c) 2025 Deep Robotics
# SPDX-License-Identifier: BSD 3-Clause

# Copyright (c) 2024-2025 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

from isaaclab.utils import configclass

from rl_training.tasks.manager_based.locomotion.velocity.velocity_env_cfg import LocomotionVelocityRoughEnvCfg
# from isaaclab.sensors.ray_caster import GridPatternCfg
##
# Pre-defined configs
##
from rl_training.assets.deeprobotics import DEEPROBOTICS_Mydog_CFG  # isort: skip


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
        # post init of parent
        super().__post_init__()

        # 200 Hz 控制：与物理步一致。父类默认 decimation=4 → 50 Hz；设为 1 则 1/(sim.dt)=1/0.005=200 Hz
        self.decimation = 4
        self.sim.render_interval = self.decimation
        if self.scene.height_scanner is not None:
            self.scene.height_scanner.update_period = self.decimation * self.sim.dt

        # ------------------------------Sence------------------------------
        self.scene.robot = DEEPROBOTICS_Mydog_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.scene.height_scanner.prim_path = "{ENV_REGEX_NS}/Robot/" + self.base_link_name
        self.scene.height_scanner_base.prim_path = "{ENV_REGEX_NS}/Robot/" + self.base_link_name
        self.scene.height_scanner.pattern_cfg.resolution = 0.07 #  = GridPatternCfg(resolution=0.07, size=[1.6, 1.0]),

        # ------------------------------Observations------------------------------
        self.observations.policy.base_lin_vel = None # type: ignore
        self.observations.policy.height_scan = None # type: ignore
        self.observations.policy.base_ang_vel.scale = 0.25
        self.observations.policy.joint_pos.scale = 1.0
        self.observations.policy.joint_vel.scale = 0.2
        self.observations.policy.joint_pos.params["asset_cfg"].joint_names = self.joint_names
        self.observations.policy.joint_vel.params["asset_cfg"].joint_names = self.joint_names

        # ------------------------------Actions------------------------------
        # reduce action scale
        self.actions.joint_pos.scale = {".*_HipX_joint": 0.2, "^(?!.*_HipX_joint).*": 0.5}  # 增加尺度以适应更大质量
        self.actions.joint_pos.clip = {".*": (-100.0, 100.0)}
        self.actions.joint_pos.joint_names = self.joint_names

        # ------------------------------Events------------------------------
        self.events.randomize_reset_base.params = {
            "pose_range": {
                "x": (-1.0, 1.0),
                "y": (-1.0, 1.0),
                "z": (0.0, 0.0),
                "roll": (-0.1, 0.1),
                "pitch": (-0.2, 0.2),
                "yaw": (-1, 1),
            },
            "velocity_range": {
                "x": (-0.2, 0.2),
                "y": (-0.2, 0.2),
                "z": (-0.2, 0.2),
                "roll": (-0.05, 0.05),
                "pitch": (-0.05, 0.05),
                "yaw": (-0.0, 0.0),
            },
        }
        self.events.randomize_rigid_body_mass.params["asset_cfg"].body_names = self.link_names # [self.base_link_name] 对机器人所有链接（link）的质量进行随机化
        #self.events.randomize_rigid_body_mass_base = None
        self.events.randomize_com_positions.params["asset_cfg"].body_names = self.base_link_name # [self.base_link_name]
        # self.events.randomize_com_positions = None
        # 使用父类 velocity_env_cfg.EventCfg 中的 EventTerm；此前设为 None 会关闭这两项
        self.events.randomize_apply_external_force_torque.params["asset_cfg"].body_names = [self.base_link_name]
        # randomize_push_robot 保持父类默认：mode=interval，约每 10–15s 随机推一次 root 线速度
        self.events.randomize_actuator_gains.params["asset_cfg"].joint_names = self.joint_names #对所有关节的执行器增益（如PID参数）进行随机化

        # scale down the terrains because the robot is small
        self.scene.terrain.terrain_generator.sub_terrains["boxes"].grid_height_range = (0.025, 0.1)
        self.scene.terrain.terrain_generator.sub_terrains["random_rough"].noise_range = (0.01, 0.03)
        self.scene.terrain.terrain_generator.sub_terrains["random_rough"].noise_step = 0.01

        # ------------------------------Rewards------------------------------
        self.rewards.action_rate_l2.weight = -0.005  # 略微减少惩罚以允许更大动作变化
        # self.rewards.smoothness_2.weight = -0.0075

        # 姿态稳定性奖励（防止摔倒）
        self.rewards.base_height_l2.weight = -3.0  # 增加惩罚以维持高度
        self.rewards.base_height_l2.params["target_height"] = 0.34  # 略微增加目标高度
        self.rewards.base_height_l2.params["asset_cfg"].body_names = [self.base_link_name]
        self.rewards.lin_vel_z_l2.weight = -1.0  # 增加垂直速度惩罚
        self.rewards.ang_vel_xy_l2.weight = -0.6  # 增加俯仰滚转惩罚
        self.rewards.flat_orientation_l2.weight = -3.0  # 增加倾斜惩罚

        # 略提高 threshold：更难拿到空中奖励，减轻“拼命抬某条腿”的倾向；可与 weight 一起微调
        self.rewards.feet_air_time.weight = 0.2
        self.rewards.feet_air_time.params["threshold"] = 0.4
        self.rewards.feet_air_time.params["sensor_cfg"].body_names = [self.foot_link_name]
        # 加强四足触地/腾空时间一致性，抑制长期“三条腿承托、一条腿偷懒”的步态
        self.rewards.feet_air_time_variance.weight = -0.3
        self.rewards.feet_air_time_variance.params["sensor_cfg"].body_names = [self.foot_link_name]
        # 对角小跑：两对同步足 (FL-HR)、(FR-HL)，与四足标准 trot 一致，显式约束四条腿参与步态
        self.rewards.feet_gait.weight = 0.2
        self.rewards.feet_gait.params["synced_feet_pair_names"] = (("FL_FOOT", "HR_FOOT"), ("FR_FOOT", "HL_FOOT"))
        self.rewards.feet_gait.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_slide.weight = -0.005 #脚步滑动惩罚（略减弱，允许适当滑动以探索步态）
        self.rewards.feet_slide.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_slide.params["asset_cfg"].body_names = [self.foot_link_name]
        
        # 当命令速度很小<0.1时，惩罚关节运动，鼓励机器人静止站立。
        self.rewards.stand_still.weight = -0.5
        self.rewards.stand_still.params["asset_cfg"].joint_names = self.joint_names
        self.rewards.stand_still.params["command_threshold"] = 0.05

        #self.rewards.feet_height_body.weight = None
         #脚部相对于基座高度惩罚：鼓励脚部保持适当高度，防止过高或过低。
        # self.rewards.feet_height_body.params["target_height"] = -0.4
        # self.rewards.feet_height_body.params["asset_cfg"].body_names = [self.foot_link_name]
        # self.rewards.feet_height.weight = -0.1 # 惩罚脚部绝对高度
        # self.rewards.feet_height.params["asset_cfg"].body_names = [self.foot_link_name]
        # self.rewards.feet_height.params["target_height"] = 0.02

        # 增强速度追踪奖励，直接鼓励向目标线速度移动
        self.rewards.track_lin_vel_xy_exp.weight = 1.0  # 略微增加以补偿更慢响应
        self.rewards.track_ang_vel_z_exp.weight = 0.4

        #约束惩罚（防止不安全行为）
        self.rewards.contact_forces.weight = 0 #-1e-3 # 惩罚接触力过大
        self.rewards.contact_forces.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.undesired_contacts.weight = -1.0  # 惩罚非脚部接触
        self.rewards.undesired_contacts.params["sensor_cfg"].body_names = [f"^(?!.*{self.foot_link_name}).*"]
        self.rewards.joint_deviation_l1.weight = -0.1 # 惩罚髋关节过度偏离
        self.rewards.joint_deviation_l1.params["asset_cfg"].joint_names = [".*HipX.*"]

        self.rewards.joint_torques_l2.weight = -5e-6  # 略微减少力矩惩罚
        self.rewards.joint_acc_l2.weight = -2e-8
        self.rewards.joint_power.weight = -5e-6
        


        # If the weight of rewards is 0, set rewards to None
        if self.__class__.__name__ == "DeeproboticsMydogRoughEnvCfg":
            self.disable_zero_weight_rewards()

        # ------------------------------Terminations------------------------------
        self.terminations.illegal_contact = None
        # 重新启用非法接触终止，只要非脚部触地，直接重置环境
        #self.terminations.illegal_contact.params["sensor_cfg"].body_names = [self.base_link_name, ".*_THIGH", ".*_SHANK"]
        self.terminations.bad_orientation_2 = None

        # ------------------------------Curriculums------------------------------
        # self.curriculum.command_levels.params["range_multiplier"] = (0.2, 1.0)
        self.curriculum.command_levels = None
        # ------------------------------Commands------------------------------
        self.commands.base_velocity.ranges.lin_vel_x = (-2.0, 2.0)  # 减少最大速度
        self.commands.base_velocity.ranges.lin_vel_y = (-1.0, 1.0)
        self.commands.base_velocity.ranges.ang_vel_z = (-2.0, 2.0)