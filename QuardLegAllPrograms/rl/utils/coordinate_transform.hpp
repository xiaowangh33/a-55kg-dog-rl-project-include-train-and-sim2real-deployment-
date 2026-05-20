#pragma once

#include <cstdlib>  // getenv, strtof

/**
 * @brief 坐标系/编码换算相关的统一配置入口
 *
 * 当前主要用于：
 * 1) HipY 关节在「机器人坐标系」与「RL策略坐标系」之间的固定偏置；
 * 2) RL 输出侧对 Knee 目标附加一个统一支撑偏置，便于实机快速验证支撑是否不足。
 *
 * - 默认：0（表示电机读数与 URDF / 训练一致，无需加减）
 * - 运行时标定：设置环境变量 `HIPY_OFFSET_RAD`（弧度），在策略观测里对 HipY 做减、在动作输出后做加，
 *   用于实机编码器零点与 Isaac URDF 不一致时（见 Mydog_test_policy_runner_onnx 中用法）。
 *
 * 训练参考：`四足机器人/QuardLegAllPrograms/rl/训练时部分文件供参考/rough_env_cfg.py` 中 joint 命名顺序与
 * `rl_training_obs_alignment.hpp` 中的 scale 需与部署 ONNX 一致；若训练在仿真里未使用 HipY 偏置而实机需要，
 * 仅部署端设置 HIPY_OFFSET_RAD 即可，但需与标定测量一致。
 *
 * 若怀疑 RL 首帧对真机的膝关节支撑不足，可只在部署端设置 `KNEE_SUPPORT_OFFSET_RAD` 给四个 Knee
 * 目标增加一个统一偏置；该偏置只加在动作输出侧，不改策略观测。
 */
namespace coordinate_transform {

/** 编译期默认偏置（弧度）；与 HipYOffsetRad() 在未设置环境变量时一致 */
inline constexpr float kHipYOffsetRad = 0.0f;

/**
 * @brief HipY 偏置（弧度），启动时读一次 HIPY_OFFSET_RAD；未设置则返回 kHipYOffsetRad。
 * 单位：弧度；正值表示「机器人读数比策略坐标系大多少」时在观测中减去该值。
 */
inline float HipYOffsetRad() {
    static const float value = []() -> float {
        const char* s = std::getenv("HIPY_OFFSET_RAD");
        if (!s || !*s) {
            return kHipYOffsetRad;
        }
        char* end = nullptr;
        const float v = std::strtof(s, &end);
        if (end == s) {
            return kHipYOffsetRad;
        }
        return v;
    }();
    return value;
}

// HipY 关节索引（12自由度顺序中）：1(FL), 4(FR), 7(HL), 10(HR)
inline constexpr int kHipYJointIndices[4] = {1, 4, 7, 10};

/** 编译期默认 Knee 支撑偏置（弧度）；只作用在动作输出，不作用在观测 */
inline constexpr float kKneeSupportOffsetRad = 0.0f;

/**
 * @brief RL 输出侧 Knee 统一支撑偏置（弧度），启动时读一次 KNEE_SUPPORT_OFFSET_RAD。
 * 单位：弧度；正值表示给四个 Knee 的目标位置统一增加该偏置，便于验证真机支撑是否不足。
 */
inline float KneeSupportOffsetRad() {
    static const float value = []() -> float {
        const char* s = std::getenv("KNEE_SUPPORT_OFFSET_RAD");
        if (!s || !*s) {
            return kKneeSupportOffsetRad;
        }
        char* end = nullptr;
        const float v = std::strtof(s, &end);
        if (end == s) {
            return kKneeSupportOffsetRad;
        }
        return v;
    }();
    return value;
}

// Knee 关节索引（12自由度顺序中）：2(FL), 5(FR), 8(HL), 11(HR)
inline constexpr int kKneeJointIndices[4] = {2, 5, 8, 11};

}  // namespace coordinate_transform

