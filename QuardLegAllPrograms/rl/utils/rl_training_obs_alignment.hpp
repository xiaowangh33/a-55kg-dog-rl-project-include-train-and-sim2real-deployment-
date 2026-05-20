/**
 * @file rl_training_obs_alignment.hpp
 * @brief ONNX 策略观测维度与训练侧 scale 约定（与 Isaac Lab 参考 cfg 对齐，便于核对）
 *
 * 完整父类 `LocomotionVelocityRoughEnvCfg` 不在本仓库时，以
 * `训练时部分文件供参考/rough_env_cfg.py` 为准；若升级训练代码，需重新核对
 * `projected_gravity` 是否在子类中被覆盖 scale。
 *
 * 部署前与训练 cfg 对齐检查清单（见同一目录下 rough_env_cfg.py 中 DeeproboticsMydogRoughEnvCfg）：
 * - base_ang_vel.scale = 0.25  ↔ kScaleBaseAngVel
 * - joint_vel.scale = 0.2      ↔ kScaleJointVel（与 MydogTestPolicyRunnerONNX::dof_vel_scale_ 一致）
 * - joint_pos.scale = 1.0      ↔ kScaleJointPos（策略里对关节位置做减 default 后与训练一致即可）
 * - 观测向量拼接顺序须与 policy 网络一致：ω、projected_gravity、cmd_vel、joint_pos、joint_vel、last_action
 * - HipY 实机零位与 URDF 不一致时，训练侧若未包含该偏置，需用环境变量 HIPY_OFFSET_RAD（见 coordinate_transform.hpp）
 */

#pragma once

namespace rl_training_obs {

// 与 MydogTestPolicyRunnerONNX::current_obs_ 拼接顺序一致（共 45 维）
inline constexpr int kDimBaseOmega = 3;
inline constexpr int kDimProjectedGravity = 3;
inline constexpr int kDimCmdVel = 3;
inline constexpr int kDimJointPos = 12;
inline constexpr int kDimJointVel = 12;
inline constexpr int kDimLastAction = 12;
inline constexpr int kObsTotal = kDimBaseOmega + kDimProjectedGravity + kDimCmdVel +
                                 kDimJointPos + kDimJointVel + kDimLastAction;

// 与 rough_env_cfg.py (DeeproboticsMydogRoughEnvCfg) 中 observations.policy 一致
inline constexpr float kScaleBaseAngVel = 0.25f;
inline constexpr float kScaleJointVel = 0.05f;
inline constexpr float kScaleJointPos = 1.0f;
// 参考 cfg 未显式设置 projected_gravity；Isaac Lab 速度任务模板通常为 1.0，部署端未再乘系数。
inline constexpr float kScaleProjectedGravityExpected = 1.0f;

}  // namespace rl_training_obs
