/**
 * @file Mydog_integrated_hardware_interface.hpp
 * @brief 整合的硬件接口，连接IMU和EtherCAT电机
 * @details 
 * - 从IMU读取姿态、加速度、角速度
 * - 从EtherCAT读取电机位置、速度、力矩
 * - 将位置命令转换为力矩命令（使用mujoco_simulation.py中的公式）
 * - 发送力矩命令到EtherCAT电机
 * - 添加详细的调试输出和时钟管理
 */

#ifndef MYDOG_INTEGRATED_HARDWARE_INTERFACE_HPP_
#define MYDOG_INTEGRATED_HARDWARE_INTERFACE_HPP_

#include "../robot_interface.h"
#include "basic_function.hpp"  // RpyToRm：与 idle/standup/RL 观测里 base_rot_mat 完全一致
#include <thread>
#include <atomic>
#include <chrono>
#include <iostream>
#include <iomanip>
#include <cmath>
#include <mutex>
#include <algorithm>
#include <cstdint>
#include <cstdlib>

// IMU相关头文件（C代码，需要extern "C"声明）
extern "C" {
#include "../../../../imu/products-master/drivers/hipnuc_dec.h"
#include "../../../../imu/products-master/examples/C/serial_port.h"
}

// EtherCAT相关
#include "ethercat_motor_controller.hpp"

// Pinocchio 刚体动力学（含地面反力的静态重力补偿）
#include <pinocchio/fwd.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>

using namespace types;

namespace {

/** 环境变量 RL_TORQUE_TRACE=1：周期性打印 PD 力矩与安全层裁剪差异（相关打印已暂时注释时可忽略） */
[[maybe_unused]] inline bool RlTorqueTraceEnabled() {
    static const bool kOn = []() {
        const char* s = std::getenv("RL_TORQUE_TRACE");
        return s && s[0] == '1' && s[1] == '\0';
    }();
    return kOn;
}

}  // namespace

namespace interface {

class MydogIntegratedHardwareInterface : public RobotInterface
{
private:
    // IMU相关
    std::string imu_port_;
    int imu_baud_;
    int imu_fd_;
    hipnuc_raw_t hipnuc_raw_;
    std::thread imu_thread_;
    std::atomic<bool> imu_running_;
    
    // EtherCAT相关
    std::string ec_interface_;
    std::unique_ptr<EtherCATMotorController> ec_controller_;
    std::thread ec_thread_;
    std::atomic<bool> ec_running_;
    
    // 数据缓存
    Vec3f rpy_;           // 姿态角 (rad)
    Vec3f acc_;           // 加速度 (m/s²)
    Vec3f omega_body_;    // 角速度 (rad/s)，已对陀螺做偏置校正（无低通）
    mutable std::mutex imu_mutex_;  // 保护 rpy_/acc_/omega_body_ 的互斥锁

    // IMU 轻量软件滤波：送入状态估计 / RL 前克制处理（仅实机解码后）
    // 加速度：一阶巴特沃斯低通（单极点），fc≈30Hz，抑制足端冲击频带；不用移动平均以免群延迟过大
    // 陀螺：不加低通；仅在接近静止时缓慢估计偏置并扣除
    Vec3f acc_lpf_y_;  // 加速度滤波器状态（各轴一阶 IIR 输出）
    Vec3f gyro_bias_est_;
    std::chrono::steady_clock::time_point last_imu_filter_time_;
    bool imu_acc_lpf_initialized_;
    static constexpr float kImuAccButterworthFcHz = 30.0f;  // 推荐 20–40 Hz
    static constexpr float kImuGyroStaticNormRadS = 0.12f;  // 认为静止的角速度模长阈值
    static constexpr float kImuGyroBiasLearnRate = 0.004f;  // 静止时偏置每步跟踪系数（小=稳）
    // 总开关：关则加速度/陀螺均不做上述软件处理（原始解码值直接输出，与加滤波前一致）
    std::atomic<bool> imu_software_filter_enabled_{true};
    std::atomic<bool> imu_filter_need_reset_{false};

    VecXf joint_pos_;      // 关节位置 (rad)
    VecXf joint_vel_;      // 关节速度 (rad/s)
    VecXf joint_tau_;      // 关节力矩 (Nm)
    VecXf joint_pos_counts_;  // 关节位置 (编码器计数)
    VecXf initial_positions_; // 初始位置 (编码器计数)，首帧采样完成标志与限位检查门控
    std::atomic<bool> initial_positions_set_; // 初始位置是否已设置
    
    // 时间戳管理
    std::chrono::steady_clock::time_point start_time_;
    double current_timestamp_;  // 秒
    
    // 调试输出控制
    bool debug_enabled_;
    std::chrono::steady_clock::time_point last_debug_time_;
    double debug_interval_;  // 秒
    
    // 位置到力矩转换参数（从mujoco_simulation.py）
    // τ = kp*(q_d - q) + kd*(dq_d - dq) + τ_ff
    VecXf kp_cmd_;      // 位置增益
    VecXf kd_cmd_;       // 速度增益
    VecXf pos_cmd_;      // 目标位置
    VecXf vel_cmd_;      // 目标速度
    VecXf tau_ff_;       // 前馈力矩
    VecXf computed_tau_; // 1kHz 重算后的当前下发力矩快照（仅用于诊断/外部读取）
    // 说明：真正的 PD+门控+摩擦 在 EtherCAT 线程(~1kHz)里用最新关节状态重算；
    // SetJointCommand(~50Hz) 只更新 setpoints 与 gc_raw_cached_，由 tau_mutex_ 保护。
    std::mutex tau_mutex_;

    // Pinocchio 重力补偿 raw 缓存：50Hz 用当前 IMU/关节角算出的每关节 gc_raw_scaled（未门控）；
    // 1kHz 侧在用最新 pd_err 做方向门控后再叠加。
    VecXf gc_raw_cached_;
    bool  gc_cache_valid_{false};
    
    // ========== Pinocchio 重力补偿 ==========
    pinocchio::Model pin_model_;
    pinocchio::Data pin_data_;
    Eigen::VectorXd pin_q_;     // 19维: [base_pos(3), base_quat(4), joints(12)]
    Eigen::VectorXd pin_v_;     // 18维: 全零（静态补偿不需要速度）
    Eigen::VectorXd pin_a_;     // 18维: 全零
    PINOCCHIO_ALIGNED_STD_VECTOR(pinocchio::Force) pin_fext_; // 外力（地面反力）
    std::array<pinocchio::FrameIndex, 4> foot_frame_ids_;     // FL/FR/HL/HR 足端帧
    double total_mass_{0.0};    // 机器人总质量（kg），从 URDF 惯量自动求和
    float gravity_comp_scale_;  // 补偿缩放系数（默认 1.0，可 0~2.0 微调）
    float gravity_comp_scale_type_[3];  // 分关节类型缩放: [0]=HipX, [1]=HipY, [2]=Knee
    bool gravity_comp_directional_{true}; // 方向门控：仅在补偿方向与PD误差同向时施加
    bool gravity_comp_enabled_; // 重力补偿总开关（用户/环境变量意图）
    bool pin_model_loaded_{false};  // URDF 已成功载入 Pinocchio（失败时禁止算）
    std::string urdf_path_;     // URDF 文件路径
    
    // ========== 摩擦补偿 ==========
    // 模型: τ_friction = coulomb * tanh(dq / vel_threshold) + viscous * dq
    // coulomb 项抵消静/动摩擦（与速度方向同向），viscous 项抵消粘性阻尼
    bool friction_comp_enabled_{true};
    float friction_coulomb_[12];     // 库仑摩擦力矩 (Nm)，按关节索引
    float friction_viscous_[12];     // 粘性摩擦系数 (Nm·s/rad)，按关节索引
    float friction_vel_threshold_;   // tanh 平滑阈值 (rad/s)，避免零速抖振
    
    // ========== 单腿调试开关 ==========
    // ⚠️ 用于单独调试某一条腿，禁用其他腿的控制
    // 格式：LEG_ENABLED[腿索引] = true/false
    // 腿索引：FL=0, FR=1, HL=2, HR=3
    // 关节索引：FL(0,1,2), FR(3,4,5), HL(6,7,8), HR(9,10,11)
    bool leg_enabled_[4];  // 每条腿的启用状态
    mutable std::mutex leg_enabled_mutex_; // 保护leg_enabled_的互斥锁（mutable允许在const函数中使用）
    
    // EtherCAT初始化等待时间（秒）
    static constexpr double EC_INIT_WAIT_TIME = 3.0;
    
    // ========== 关节索引到EtherCAT从站编号的映射配置 ==========
    // ⚠️ 重要：根据实际硬件连接，修改下面的映射关系
    // 格式：JOINT_TO_SLAVE_MAP[关节索引] = EtherCAT从站编号（从1开始）
    // 关节顺序：FL_HipX(0), FL_HipY(1), FL_Knee(2), FR_HipX(3), FR_HipY(4), FR_Knee(5),
    //           HL_HipX(6), HL_HipY(7), HL_Knee(8), HR_HipX(9), HR_HipY(10), HR_Knee(11)
    // 
    // 默认配置：假设关节索引i对应从站编号i+1（如果需要修改，请修改下面的数组）
    static constexpr int JOINT_TO_SLAVE_MAP[12] = {
        1,  
        2,  
        3,  
        12,  
        11,  
        10,  
        6,  
        5,  
        4,  
        8, 
        9, 
        7  
    };
    
    // 辅助函数：根据关节索引获取EtherCAT从站编号
    int GetSlaveNumFromJoint(int joint_idx) const {
        if (joint_idx >= 0 && joint_idx < 12) {
            return JOINT_TO_SLAVE_MAP[joint_idx];
        }
        return -1;  // 无效索引
    }
    
    // 辅助函数：根据关节索引获取电机索引（在motors_数组中的索引）
    // 注意：motors_数组索引 = 从站编号 - 1（因为从站编号从1开始，数组索引从0开始）
    int GetMotorIndexFromJoint(int joint_idx) const {
        int slave_num = GetSlaveNumFromJoint(joint_idx);
        if (slave_num > 0) {
            return slave_num - 1;  // 从站编号转电机索引
        }
        return -1;  // 无效索引
    }
    
    // ========== 符号反转映射配置（已废弃，由 JOINT_ENCODER_TO_URDF_SIGN 取代）==========
    // 新标定后，编码器→URDF 方向和力矩方向统一由 JOINT_ENCODER_TO_URDF_SIGN 处理。
    // 位置转换不再需要 sign_flip；力矩方向使用 JOINT_ENCODER_TO_URDF_SIGN。
    // 保留此数组仅为兼容性，全部设为 1。
    static constexpr int JOINT_SIGN_FLIP_MAP[12] = {
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1
    };
    
    // GetSignFlip 现在返回 JOINT_ENCODER_TO_URDF_SIGN，用于力矩方向转换
    int GetSignFlip(int joint_idx) const {
        if (joint_idx >= 0 && joint_idx < 12) {
            return JOINT_ENCODER_TO_URDF_SIGN[joint_idx];
        }
        return 1;
    }
    
    // 辅助函数：根据关节索引获取腿索引
    // 返回：0=FL, 1=FR, 2=HL, 3=HR, -1=无效
    int GetLegIndexFromJoint(int joint_idx) const {
        if (joint_idx >= 0 && joint_idx < 12) {
            return joint_idx / 3;  // 每3个关节一条腿
        }
        return -1;
    }
    
    // 检查关节所属的腿是否被启用（内部使用，线程安全）
    bool IsLegEnabled(int joint_idx) const {
        int leg_idx = GetLegIndexFromJoint(joint_idx);
        if (leg_idx < 0 || leg_idx >= 4) {
            return false;  // 无效索引，默认禁用
        }
        std::lock_guard<std::mutex> lock(leg_enabled_mutex_);
        return leg_enabled_[leg_idx];
    }
    
    // 电机额定力矩数组（Nm）- 根据实际硬件规格
    // 关节顺序：FL_HipX, FL_HipY, FL_Knee, FR_HipX, FR_HipY, FR_Knee, 
    //           HL_HipX, HL_HipY, HL_Knee, HR_HipX, HR_HipY, HR_Knee
    // 前两个关节（HipX, HipY）：28 Nm，第三个关节（Knee）：65 Nm
    static constexpr double RATED_TORQUE_FL_HipX = 84.0;   // 关节0
    static constexpr double RATED_TORQUE_FL_HipY = 84.0;   // 关节1
    static constexpr double RATED_TORQUE_FL_Knee = 180.0;   // 关节2
    static constexpr double RATED_TORQUE_FR_HipX = 84.0;   // 关节3
    static constexpr double RATED_TORQUE_FR_HipY = 84.0;   // 关节4
    static constexpr double RATED_TORQUE_FR_Knee = 180.0;   // 关节5
    static constexpr double RATED_TORQUE_HL_HipX = 84.0;   // 关节6
    static constexpr double RATED_TORQUE_HL_HipY = 84.0;   // 关节7
    static constexpr double RATED_TORQUE_HL_Knee = 180.0;   // 关节8
    static constexpr double RATED_TORQUE_HR_HipX = 84.0;   // 关节9
    static constexpr double RATED_TORQUE_HR_HipY = 84.0;   // 关节10
    static constexpr double RATED_TORQUE_HR_Knee = 180.0;   // 关节11
    
    // 旧的全局标度（仅当未使用「度标定」时回退）
    static constexpr double ENCODER_COUNTS_PER_REV = 1572840.0;  // 编码器计数/圈（名义值）
    static constexpr double LEGACY_RAD_PER_COUNT = 2.0 * M_PI / ENCODER_COUNTS_PER_REV;
    
    // ========== 编码器角度标定（4.2 版 - 基于真机标定文件）==========
    // 转换公式：q_urdf = CALIB_URDF_RAD[i] + JOINT_ENCODER_TO_URDF_SIGN[i]
    //                     * (counts - CALIB_ENCODER_COUNT[i]) * URDF_RAD_PER_ENCODER_COUNT
    // 标度：1° = 4369 编码器计数
    static constexpr double ENCODER_COUNTS_PER_DEGREE = 4369.0;
    static constexpr double URDF_RAD_PER_ENCODER_COUNT =
        (M_PI / 180.0) / ENCODER_COUNTS_PER_DEGREE;  // rad / count
    
    // 标定锚点：已知 URDF 角度 ↔ 编码器计数 对应关系（来自真机标定）
    // 与 4.2 urdf-真机关节电机标定文件.txt：标定URDF 列一致（HipY 锚点亦为 0）
    static constexpr double CALIB_URDF_RAD[12] = {
         0.0,    // j0  FL_HipX   标定URDF=0,    编码=-352855
         0.0,    // j1  FL_HipY   标定URDF=0,     编码=0
         0.0,    // j2  FL_Knee   标定URDF=0,    编码=0
         0.0,    // j3  FR_HipX   标定URDF=0,    编码=-347850
         0.0,    // j4  FR_HipY   标定URDF=0,     编码=0
         0.0,    // j5  FR_Knee   标定URDF=0,    编码=-6500
         0.0,    // j6  HL_HipX   标定URDF=0,    编码=-351619
         0.0,    // j7  HL_HipY   标定URDF=0,     编码=0
         0.0,    // j8  HL_Knee   标定URDF=0,    编码=12
         0.0,    // j9  HR_HipX   标定URDF=0,    编码=-351060
         0.0,    // j10 HR_HipY   标定URDF=0,     编码=0
         0.0     // j11 HR_Knee   标定URDF=0,    编码=2950
    };
    static constexpr int32_t CALIB_ENCODER_COUNT[12] = {
        -352855,  // j0  FL_HipX   slave 1
         0,       // j1  FL_HipY   slave 2
         0,       // j2  FL_Knee   slave 3
        -347850,  // j3  FR_HipX   slave 12
         0,       // j4  FR_HipY   slave 11
        -6500,    // j5  FR_Knee   slave 10
        -351619,  // j6  HL_HipX   slave 6
         0,       // j7  HL_HipY   slave 5
         12,      // j8  HL_Knee   slave 4
        -351060,  // j9  HR_HipX   slave 8
         0,       // j10 HR_HipY   slave 9
         2950     // j11 HR_Knee   slave 7
    };
    
    // 编码器→URDF 方向符号：+1 编码器增大→URDF 角度增大；-1 编码器增大→URDF 角度减小
    // 同时也是力矩方向符号：URDF 正力矩对应电机正/负力矩
    // 判定依据：标定锚点与已知上/下限的编码器变化方向
    static constexpr int8_t JOINT_ENCODER_TO_URDF_SIGN[12] = {
         1,   // j0  FL_HipX  enc↑→URDF↑  (锚点→上限1.18: enc从-352855→-1900, 增大)
        -1,   // j1  FL_HipY  enc↑→URDF↓  (锚点→上限正值: enc从0→-252000, 减小)
         1,   // j2  FL_Knee  enc↑→URDF↑  (锚点→上限2.1:  enc从0→520800, 增大)
        -1,   // j3  FR_HipX  enc↑→URDF↓  (锚点→下限-1.18: enc从-347850→-1000, 增大但URDF减)
         1,   // j4  FR_HipY  enc↑→URDF↑  (锚点→上限正值: enc从0→48000, 增大)
         1,   // j5  FR_Knee  enc↑→URDF↑  (锚点→上限2.1:  enc从-6500→507800, 增大)
         1,   // j6  HL_HipX  enc↑→URDF↑  (锚点→上限1.18: enc从-351619→-108, 增大)
        -1,   // j7  HL_HipY  enc↑→URDF↓  (锚点→上限正值: enc从0→-238000, 减小)
         1,   // j8  HL_Knee  enc↑→URDF↑  (锚点→上限2.1:  enc从12→515400, 增大)
        -1,   // j9  HR_HipX  enc↑→URDF↓  (锚点→下限-1.18: enc从-351060→-610, 增大但URDF减)
        -1,   // j10 HR_HipY  enc↑→URDF↓  (锚点→上限正值: enc从0→-178000, 减小)
         1    // j11 HR_Knee  enc↑→URDF↑  (锚点→上限2.1:  enc从2950→522500, 增大)
    };
    
    // ========== 编码器硬性安全限位（来自真机标定文件，最高优先级）==========
    // 编码器计数绝对不允许超出此范围，超出则立即零力矩
    static constexpr int32_t SAFETY_ENCODER_MIN[12] = {
        -512000,   // j0  FL_HipX  (下限URDF对应)
        -252000,   // j1  FL_HipY  (上限URDF对应, 方向反)
              0,   // j2  FL_Knee  (下限URDF=0)
        -502000,   // j3  FR_HipX  (上限URDF对应, 方向反)
        -994000,   // j4  FR_HipY  (下限URDF对应)
          -6500,   // j5  FR_Knee  (下限URDF=0)
        -505000,   // j6  HL_HipX  (下限URDF对应)
        -238000,   // j7  HL_HipY  (上限URDF对应, 方向反)
             12,   // j8  HL_Knee  (下限URDF=0)
        -504000,   // j9  HR_HipX  (上限URDF对应, 方向反)
        -178000,   // j10 HR_HipY  (上限URDF对应, 方向反)
           2950    // j11 HR_Knee  (下限URDF=0)
    };
    static constexpr int32_t SAFETY_ENCODER_MAX[12] = {
          -1900,   // j0  FL_HipX  (上限URDF=1.18)
         792000,   // j1  FL_HipY  (下限URDF对应, 方向反)
         520800,   // j2  FL_Knee  (上限URDF=2.1)
          -1000,   // j3  FR_HipX  (下限URDF=-1.18, 方向反)
          48000,   // j4  FR_HipY  (上限URDF对应)
         507800,   // j5  FR_Knee  (上限URDF=2.1)
           -108,   // j6  HL_HipX  (上限URDF=1.18)
         804000,   // j7  HL_HipY  (下限URDF对应, 方向反)
         515400,   // j8  HL_Knee  (上限URDF=2.1)
           -610,   // j9  HR_HipX  (下限URDF=-1.18, 方向反)
         860000,   // j10 HR_HipY  (下限URDF对应, 方向反)
         522500    // j11 HR_Knee  (上限URDF=2.1)
    };
    /*
     * 标定对照表（4.2版）：
     * idx  关节       从站  标定URDF  标定编码    方向   安全enc_min  安全enc_max
     * 0    FL_HipX     1    0.0     -352855     +1    -512000      -1900
     * 1    FL_HipY     2    0.0          0     -1    -252000     792000
     * 2    FL_Knee     3    0.0          0     +1          0     520800
     * 3    FR_HipX    12    0.0    -347850     -1    -502000      -1000
     * 4    FR_HipY    11    0.0          0     +1    -994000      48000
     * 5    FR_Knee    10    0.0     -6500      +1      -6500     507800
     * 6    HL_HipX     6    0.0    -351619     +1    -505000       -108
     * 7    HL_HipY     5    0.0          0     -1    -238000     804000
     * 8    HL_Knee     4    0.0         12     +1         12     515400
     * 9    HR_HipX     8    0.0    -351060     -1    -504000       -610
     * 10   HR_HipY     9    0.0          0     -1    -178000     860000
     * 11   HR_Knee     7    0.0       2950     +1       2950     522500
     */
    
    // ========== URDF 关节角限位（与 rl/description/dog.urdf 中各 *HipX_joint / *HipY_joint / *Knee_joint 一致）==========
    // 控制与观测使用与仿真相同的弧度：q_urdf = joint_pos_(i) + JOINT_URDF_ZERO_OFFSET_RAD[i]
    // joint_pos_ 为 URDF 坐标系角度；若实机编码器零位与 URDF 零位不一致，只改 JOINT_URDF_ZERO_OFFSET_RAD，勿改 URDF 上下界。
    static constexpr double URDF_JOINT_LOWER_RAD[12] = {
        -1.178, -3.84, 0.0,   // FL HipX, HipY, Knee
        -1.178, -3.84, 0.0,   // FR
        -1.178, -3.84, 0.0,   // HL
        -1.178, -3.84, 0.0    // HR
    };
    static constexpr double URDF_JOINT_UPPER_RAD[12] = {
        1.178, 0.26, 2.1,
        1.178, 0.26, 2.1,
        1.178, 0.26, 2.1,
        1.178, 0.26, 2.1
    };
    static constexpr double JOINT_URDF_ZERO_OFFSET_RAD[12] = {
        0, 0, 0, 
        0, 0, 0, 
        0, 0, 0, 
        0, 0, 0
    };
    
    /** 编码器计数 → URDF 关节角（弧度）：基于真机标定锚点 + 4369 counts/° 标度
     *  公式：q_urdf = CALIB_URDF_RAD + SIGN * (counts - CALIB_ENCODER_COUNT) * RAD_PER_COUNT
     *  返回值即 URDF 关节角，不再乘 sign_flip（方向已由 JOINT_ENCODER_TO_URDF_SIGN 处理）*/
    double JointEncoderCountsToJointPosRad(int joint_idx, int32_t pos_counts) const {
        if (joint_idx < 0 || joint_idx >= 12) {
            return static_cast<double>(pos_counts) * LEGACY_RAD_PER_COUNT;
        }
        const double q_urdf = CALIB_URDF_RAD[joint_idx]
            + static_cast<double>(JOINT_ENCODER_TO_URDF_SIGN[joint_idx])
                * (static_cast<double>(pos_counts) - static_cast<double>(CALIB_ENCODER_COUNT[joint_idx]))
                * URDF_RAD_PER_ENCODER_COUNT;
        return q_urdf - JOINT_URDF_ZERO_OFFSET_RAD[joint_idx];
    }
    
    // 根据关节索引获取额定力矩
    double GetRatedTorque(int joint_idx) const {
        const double rated_torques[] = {
            RATED_TORQUE_FL_HipX, RATED_TORQUE_FL_HipY, RATED_TORQUE_FL_Knee,  // FL: 0,1,2
            RATED_TORQUE_FR_HipX, RATED_TORQUE_FR_HipY, RATED_TORQUE_FR_Knee,  // FR: 3,4,5
            RATED_TORQUE_HL_HipX, RATED_TORQUE_HL_HipY, RATED_TORQUE_HL_Knee,  // HL: 6,7,8
            RATED_TORQUE_HR_HipX, RATED_TORQUE_HR_HipY, RATED_TORQUE_HR_Knee   // HR: 9,10,11
        };
        if (joint_idx >= 0 && joint_idx < 12) {
            return rated_torques[joint_idx];
        }
        return 28.0;  // 默认值
    }
    
    // URDF 关节角（与仿真同一标定）：q_urdf = joint_pos_ + JOINT_URDF_ZERO_OFFSET_RAD
    double GetJointAngleUrdf(int joint_idx) const {
        if (joint_idx < 0 || joint_idx >= dof_num_) {
            return 0.0;
        }
        return static_cast<double>(joint_pos_(joint_idx)) + JOINT_URDF_ZERO_OFFSET_RAD[joint_idx];
    }
    
    // ========== 安全检查 1（最高优先级）：编码器硬限位 ==========
    // 原则：绝不零力矩（零力矩 = 失去支撑 = 更危险）
    // 超出或接近边界时，只禁止"继续越界方向"的力矩，始终允许"回退方向"的力矩
    // 这样 PD 控制器可以自然地将关节拉回安全范围
    bool CheckEncoderSafetyLimit(int joint_idx, double& torque_nm) const {
        if (joint_idx < 0 || joint_idx >= 12 || !initial_positions_set_.load()) {
            return false;
        }
        const int32_t enc = static_cast<int32_t>(joint_pos_counts_(joint_idx));
        const int32_t enc_min = SAFETY_ENCODER_MIN[joint_idx];
        const int32_t enc_max = SAFETY_ENCODER_MAX[joint_idx];
        const int8_t sign = JOINT_ENCODER_TO_URDF_SIGN[joint_idx];
        bool changed = false;
        
        // sign=+1 时：正 URDF 力矩 → 正电机力矩 → 编码器增大
        //            负 URDF 力矩 → 负电机力矩 → 编码器减小
        // sign=-1 时：正 URDF 力矩 → 负电机力矩 → 编码器减小
        //            负 URDF 力矩 → 正电机力矩 → 编码器增大
        
        if (enc < enc_min) {
            // 编码器已低于下限 → 禁止使编码器继续减小的力矩，允许回退（增大）
            if (sign > 0 && torque_nm < 0.0) { torque_nm = 0.0; changed = true; }
            if (sign < 0 && torque_nm > 0.0) { torque_nm = 0.0; changed = true; }
            static int log_lo[12] = {0};
            if (log_lo[joint_idx]++ % 500 == 0) {
                // std::cerr << "[编码器硬限位] 关节" << joint_idx
                //           << " enc=" << enc << " < 下限" << enc_min
                //           << " → 仅允许回退方向力矩\n";
            }
        } else if (enc > enc_max) {
            // 编码器已高于上限 → 禁止使编码器继续增大的力矩，允许回退（减小）
            if (sign > 0 && torque_nm > 0.0) { torque_nm = 0.0; changed = true; }
            if (sign < 0 && torque_nm < 0.0) { torque_nm = 0.0; changed = true; }
            static int log_hi[12] = {0};
            if (log_hi[joint_idx]++ % 500 == 0) {
                // std::cerr << "[编码器硬限位] 关节" << joint_idx
                //           << " enc=" << enc << " > 上限" << enc_max
                //           << " → 仅允许回退方向力矩\n";
            }
        } else {
            // 在安全范围内，检查是否接近边界（margin 区域内同样限制方向）
            constexpr int32_t margin = 2000;
            if (enc <= enc_min + margin) {
                if (sign > 0 && torque_nm < 0.0) { torque_nm = 0.0; changed = true; }
                if (sign < 0 && torque_nm > 0.0) { torque_nm = 0.0; changed = true; }
            }
            if (enc >= enc_max - margin) {
                if (sign > 0 && torque_nm > 0.0) { torque_nm = 0.0; changed = true; }
                if (sign < 0 && torque_nm < 0.0) { torque_nm = 0.0; changed = true; }
            }
            if (changed) {
                static int log_margin[12] = {0};
                if (log_margin[joint_idx]++ % 1000 == 0) {
                    // std::cout << "[编码器边界] 关节" << joint_idx << " enc=" << enc
                    //           << " 接近安全边界[" << enc_min << ", " << enc_max
                    //           << "] → 力矩已限制方向\n";
                }
            }
        }
        return changed;
    }
    
    // ========== 安全检查 2：URDF 关节角限位 ==========
    // 原则同编码器限位：只禁止继续越界方向的力矩，允许回退方向的力矩
    // 正 URDF 力矩使关节角增大，负 URDF 力矩使关节角减小
    bool CheckPositionLimitAndTorque(int joint_idx, double& torque_nm) const {
        if (joint_idx < 0 || joint_idx >= 12 || !initial_positions_set_.load()) {
            return false;
        }
        const double lo = URDF_JOINT_LOWER_RAD[joint_idx];
        const double hi = URDF_JOINT_UPPER_RAD[joint_idx];
        const double q = GetJointAngleUrdf(joint_idx);
        constexpr double edge_margin = 0.01;  // ~0.57° 边界余量
        bool changed = false;
        
        // 低于或接近下限 → 禁止负力矩（会使角度继续减小），允许正力矩（回退）
        if (q <= lo + edge_margin && torque_nm < 0.0) {
            torque_nm = 0.0;
            changed = true;
        }
        // 高于或接近上限 → 禁止正力矩（会使角度继续增大），允许负力矩（回退）
        if (q >= hi - edge_margin && torque_nm > 0.0) {
            torque_nm = 0.0;
            changed = true;
        }
        
        if (changed) {
            static int limit_log_count[12] = {0};
            if (limit_log_count[joint_idx]++ % 1000 == 0) {
                // std::cout << "[URDF限位] 关节" << joint_idx << " q_urdf=" << std::fixed
                //           << std::setprecision(4) << q << " rad 范围[" << lo << ", " << hi
                //           << "] → 仅允许回退方向力矩\n";
            }
        }
        return changed;
    }
    
    /**
     * @brief IMU数据读取线程
     */
    void ImuThreadFunc() {
        uint8_t read_buf[1024];
        
        // IMU打印已关闭
        // printf("[IMU线程] 启动，串口: %s, 波特率: %d\n", imu_port_.c_str(), imu_baud_);
        
        // 打开串口
        imu_fd_ = serial_port_open(imu_port_.c_str());
        if (imu_fd_ < 0) {
            // fprintf(stderr, "[IMU错误] 无法打开串口 %s\n", imu_port_.c_str());
            return;
        }
        
        if (serial_port_configure(imu_fd_, imu_baud_) < 0) {
            // fprintf(stderr, "[IMU错误] 无法配置串口波特率 %d\n", imu_baud_);
            serial_port_close(imu_fd_);
            return;
        }
        
        // printf("[IMU线程] 串口打开成功\n");
        
        // 发送启动命令
        char recv_buf[1024];
        serial_send_then_recv_str(imu_fd_, "LOG ENABLE\r\n", "OK\r\n", recv_buf, sizeof(recv_buf), 200);
        
        // printf("[IMU线程] 开始读取数据...\n");
        imu_acc_lpf_initialized_ = false;
        gyro_bias_est_.setZero();
        acc_lpf_y_.setZero();
        
        while (imu_running_) {
            int len = serial_port_read(imu_fd_, (char *)read_buf, sizeof(read_buf));
            if (len > 0) {
                for (int i = 0; i < len; i++) {
                    if (hipnuc_input(&hipnuc_raw_, read_buf[i]) > 0) {
                        UpdateImuData();
                    }
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        
        // printf("[IMU线程] 关闭串口...\n");
        serial_port_close(imu_fd_);
        // printf("[IMU线程] 退出\n");
    }
    
    /**
     * @brief 更新IMU数据
     */
    void UpdateImuData() {
        Vec3f new_rpy, new_acc, new_omega;
        bool updated = false;
        
        if (hipnuc_raw_.hi91.tag == 0x91) {
            new_rpy(0) = hipnuc_raw_.hi91.roll * M_PI / 180.0;
            new_rpy(1) = hipnuc_raw_.hi91.pitch * M_PI / 180.0;
            new_rpy(2) = hipnuc_raw_.hi91.yaw * M_PI / 180.0;
            new_acc(0) = hipnuc_raw_.hi91.acc[0];
            new_acc(1) = hipnuc_raw_.hi91.acc[1];
            new_acc(2) = hipnuc_raw_.hi91.acc[2];
            new_omega(0) = hipnuc_raw_.hi91.gyr[0] * M_PI / 180.0;
            new_omega(1) = hipnuc_raw_.hi91.gyr[1] * M_PI / 180.0;
            new_omega(2) = hipnuc_raw_.hi91.gyr[2] * M_PI / 180.0;
            updated = true;
        } else if (hipnuc_raw_.hi83.tag == 0x83) {
            new_rpy(0) = hipnuc_raw_.hi83.rpy[0] * M_PI / 180.0;
            new_rpy(1) = hipnuc_raw_.hi83.rpy[1] * M_PI / 180.0;
            new_rpy(2) = hipnuc_raw_.hi83.rpy[2] * M_PI / 180.0;
            new_acc(0) = hipnuc_raw_.hi83.acc_b[0];
            new_acc(1) = hipnuc_raw_.hi83.acc_b[1];
            new_acc(2) = hipnuc_raw_.hi83.acc_b[2];
            new_omega(0) = hipnuc_raw_.hi83.gyr_b[0] * M_PI / 180.0;
            new_omega(1) = hipnuc_raw_.hi83.gyr_b[1] * M_PI / 180.0;
            new_omega(2) = hipnuc_raw_.hi83.gyr_b[2] * M_PI / 180.0;
            updated = true;
        }
        
        if (updated) {
            Vec3f acc_out = new_acc;
            Vec3f omega_out = new_omega;

            if (imu_filter_need_reset_.exchange(false, std::memory_order_acq_rel)) {
                imu_acc_lpf_initialized_ = false;
                acc_lpf_y_.setZero();
                gyro_bias_est_.setZero();
            }

            if (imu_software_filter_enabled_.load(std::memory_order_relaxed)) {
                const auto now_filter = std::chrono::steady_clock::now();

                // 加速度：一阶巴特沃斯（连续原型 H(s)=wc/(s+wc)），后向欧拉，随实际帧间隔更新系数
                if (!imu_acc_lpf_initialized_) {
                    acc_lpf_y_ = new_acc;
                    last_imu_filter_time_ = now_filter;
                    imu_acc_lpf_initialized_ = true;
                } else {
                    float dt =
                        std::chrono::duration<float>(now_filter - last_imu_filter_time_).count();
                    last_imu_filter_time_ = now_filter;
                    if (dt < 1e-5f) {
                        dt = 1e-5f;
                    }
                    if (dt > 0.05f) {
                        dt = 0.05f;
                    }
                    const float wc =
                        2.0f * static_cast<float>(M_PI) * kImuAccButterworthFcHz;
                    const float k_lpf = (wc * dt) / (1.0f + wc * dt);
                    acc_lpf_y_ += k_lpf * (new_acc - acc_lpf_y_);
                }
                acc_out = acc_lpf_y_;

                // 陀螺：无低通；静止时缓慢跟踪偏置并扣除
                if (new_omega.norm() < kImuGyroStaticNormRadS) {
                    gyro_bias_est_ =
                        gyro_bias_est_ * (1.0f - kImuGyroBiasLearnRate) +
                        new_omega * kImuGyroBiasLearnRate;
                }
                omega_out = new_omega - gyro_bias_est_;
            }

            std::lock_guard<std::mutex> lock(imu_mutex_);
            rpy_ = new_rpy;
            acc_ = acc_out;
            omega_body_ = omega_out;
        }

        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(now - start_time_);
        current_timestamp_ = elapsed.count() / 1e6;
    }
    
    /**
     * @brief EtherCAT控制线程
     */
    void EcThreadFunc() {
        printf("[EtherCAT线程] 启动，网络接口: %s\n", ec_interface_.c_str());
        
        // 创建EtherCAT控制器
        ec_controller_ = std::make_unique<EtherCATMotorController>(ec_interface_);
        
        // 初始化EtherCAT
        printf("[EtherCAT] 开始初始化...\n");
        int init_result = ec_controller_->Start();
        if (init_result != 0) {
            fprintf(stderr, "[EtherCAT错误] 初始化失败，返回码: %d\n", init_result);
            return;
        }
        
        // 详细检查初始化状态
        bool is_init = ec_controller_->IsInitialized();
        size_t motor_count = ec_controller_->GetMotorCount();
        printf("[EtherCAT] 初始化完成\n");
        printf("[EtherCAT] 初始化状态: %s\n", is_init ? "成功" : "失败");
        printf("[EtherCAT] 检测到电机数量: %zu\n", motor_count);
        
        if (is_init && motor_count > 0) {
            printf("[EtherCAT] 电机详细信息:\n");
            for (size_t i = 0; i < motor_count; i++) {
                const auto& motor = ec_controller_->GetMotor(i);
                if (!motor.data) continue;
                const char* state_str = (motor.data->cia402_state == STATE_OPERATION_ENABLED) ? "已使能" : 
                                       (motor.data->cia402_state == STATE_FAULT) ? "故障" :
                                       (motor.data->cia402_state == STATE_SWITCH_ON_DISABLED) ? "未使能" : "未知";
                printf("  电机[%zu] (从站%d): 状态=%s, CiA402状态=%d, 故障=%d\n", 
                       i, motor.slave_num, state_str, motor.data->cia402_state, motor.data->fault);
            }
        }
        
        printf("[EtherCAT线程] 开始控制循环...\n");
        
        // 启动EtherCAT控制循环（在独立线程中运行）
        std::thread control_thread([this]() {
            ec_controller_->Run();
        });
        
        // 主循环：读取电机状态并发送命令
        while (ec_running_) {
            // 读取电机状态（从控制器获取）
            ReadMotorStates();
            
            // 应用力矩命令（发送到控制器）
            ApplyTorqueCommands();
            
            // 控制周期：2kHz (500us)
            std::this_thread::sleep_for(std::chrono::microseconds(500));
        }
        
        // 等待控制线程结束
        if (control_thread.joinable()) {
            control_thread.join();
        }
        
        printf("[EtherCAT线程] 关闭EtherCAT...\n");
        ec_controller_->Stop();
        printf("[EtherCAT线程] 退出\n");
    }
    
    /**
     * @brief 读取电机状态
     */
    void ReadMotorStates() {
        if (!ec_controller_ || !ec_controller_->IsInitialized()) {
            return;
        }
        
        // 从EtherCAT控制器读取电机状态
        // 位置：编码器计数 → URDF弧度（真机标定锚点 + 4369 counts/°）
        // 力矩：驱动器单位 → Nm，使用 ENCODER_TO_URDF_SIGN 转换方向
        size_t motor_count = ec_controller_->GetMotorCount();
        size_t count = (motor_count < (size_t)dof_num_) ? motor_count : (size_t)dof_num_;
        
        for (size_t i = 0; i < count; i++) {
            // 使用映射表：关节索引i → 电机索引
            int motor_idx = GetMotorIndexFromJoint((int)i);
            if (motor_idx < 0 || motor_idx >= (int)motor_count) {
                // 映射无效或超出范围，跳过此关节
                continue;
            }
            
            int32_t pos_counts = ec_controller_->GetActualPosition(motor_idx);
            int16_t tau_raw = ec_controller_->GetActualTorque(motor_idx);
            
            // 保存编码器计数（用于限位检查，限位检查使用原始计数）
            joint_pos_counts_(i) = pos_counts;
            
            // 如果初始位置未设置，设置为当前位置（首次读取时）
            // 注意：即使pos_counts为0也要设置，因为0也是有效的位置值
            static int initial_pos_count = 0;
            if (!initial_positions_set_.load()) {
                initial_positions_(i) = pos_counts;
                initial_pos_count++;
                // 当所有关节都读取过一次后，标记初始位置已设置
                if (initial_pos_count >= (int)count) {
                    initial_positions_set_.store(true);
                }
            }
            
            // 位置转换：真机标定锚点 + 方向符号 → URDF 弧度（不含 sign_flip）
            joint_pos_(i) = static_cast<float>(JointEncoderCountsToJointPosRad((int)i, pos_counts));
            
            // 力矩转换：驱动器单位 → URDF Nm
            // 使用 ENCODER_TO_URDF_SIGN 进行方向转换（正电机力矩 → 正/负 URDF 力矩）
            int torque_sign = JOINT_ENCODER_TO_URDF_SIGN[(int)i];
            double rated_torque = GetRatedTorque(i);
            joint_tau_(i) = tau_raw * rated_torque / 1000.0 * torque_sign;
            
            // 速度可以通过位置差分计算（这里简化处理）
            // 实际应该使用编码器速度反馈或位置差分
            static VecXf last_pos_ = VecXf::Zero(12);
            static std::chrono::steady_clock::time_point last_time_ = std::chrono::steady_clock::now();
            auto now = std::chrono::steady_clock::now();
            auto dt = std::chrono::duration_cast<std::chrono::microseconds>(now - last_time_).count() / 1e6;
            if (dt > 0.001) {  // 至少1ms
                joint_vel_(i) = (joint_pos_(i) - last_pos_(i)) / dt;
                last_pos_(i) = joint_pos_(i);
                last_time_ = now;
            }
        }
    }
    
    /**
     * @brief 应用力矩命令
     */
    void ApplyTorqueCommands() {
        if (!ec_controller_ || !ec_controller_->IsInitialized()) {
            return;
        }
        
        // 将计算出的力矩发送到EtherCAT电机
        // 力矩：Nm -> 驱动器单位，公式：torque_raw = tau_nm * 1000 / rated_torque
        size_t motor_count = ec_controller_->GetMotorCount();
        size_t count = (motor_count < (size_t)dof_num_) ? motor_count : (size_t)dof_num_;

        // ========== 1kHz 重算 PD + 方向门控 gc + 摩擦补偿 ==========
        // RL 目标(kp/goal_pos/kd/goal_vel/tau_ff)由 SetJointCommand(~50Hz) 缓存；
        // 这里用 EtherCAT 线程里刚由 ReadMotorStates 更新的 joint_pos_/joint_vel_ 算一次“新鲜”力矩，
        // 避免策略两次更新之间力矩零阶保持导致的跟踪迟滞。
        VecXf kp_cur(dof_num_), pos_cur(dof_num_), kd_cur(dof_num_), vel_cur(dof_num_), ff_cur(dof_num_);
        VecXf gc_raw_cur(dof_num_);
        bool  gc_valid_cur = false;
        {
            std::lock_guard<std::mutex> lock(tau_mutex_);
            kp_cur  = kp_cmd_;
            pos_cur = pos_cmd_;
            kd_cur  = kd_cmd_;
            vel_cur = vel_cmd_;
            ff_cur  = tau_ff_;
            gc_raw_cur = gc_raw_cached_;
            gc_valid_cur = gc_cache_valid_;
        }

        VecXf tau_to_apply = kp_cur.cwiseProduct(pos_cur - joint_pos_) +
                             kd_cur.cwiseProduct(vel_cur - joint_vel_) +
                             ff_cur;

        // 方向门控 + 应用重力补偿 raw（gc_raw_cached_ 由 50Hz 侧算好；本侧用最新 pd_err 做门控）
        float gc_applied[12] = {};
        bool  gc_gated[12]   = {};
        if (gc_valid_cur) {
            const int n = std::min(12, dof_num_);
            for (int i = 0; i < n; ++i) {
                const float gc_raw = gc_raw_cur(i);
                const float pd_err = pos_cur(i) - joint_pos_(i);
                if (gravity_comp_directional_ && gc_raw * pd_err < 0.0f) {
                    gc_gated[i] = true;
                    gc_applied[i] = 0.0f;
                } else {
                    gc_gated[i] = false;
                    gc_applied[i] = gc_raw;
                    tau_to_apply(i) += gc_raw;
                }
            }
        }

        // 摩擦补偿：tau_f = coulomb*tanh(dq/vt) + viscous*dq（用 1kHz 最新 dq）
        if (friction_comp_enabled_) {
            const float inv_vt = 1.0f / friction_vel_threshold_;
            const int n = std::min(12, dof_num_);
            for (int i = 0; i < n; ++i) {
                const float dq = joint_vel_(i);
                tau_to_apply(i) += friction_coulomb_[i] * std::tanh(dq * inv_vt)
                                   + friction_viscous_[i] * dq;
            }
        }

        // 全关节诊断日志（约 2s @2kHz）
        {
            static int diag_cnt = 0;
            if ((diag_cnt++ % 4000) == 0) {
                const char* jn[12] = {"FLx","FLy","FLk","FRx","FRy","FRk",
                                      "HLx","HLy","HLk","HRx","HRy","HRk"};
                const int n = std::min(12, dof_num_);
                std::cout << std::fixed << std::setprecision(3);
                std::cout << "[诊断] tau_gc : ";
                for (int i = 0; i < n; ++i) {
                    std::cout << jn[i] << "=" << gc_applied[i];
                    if (gc_gated[i]) std::cout << "(门控)";
                    std::cout << " ";
                }
                std::cout << "\n[诊断] goal   : ";
                for (int i = 0; i < n; ++i) std::cout << jn[i] << "=" << pos_cur(i) << " ";
                std::cout << "\n[诊断] actual : ";
                for (int i = 0; i < n; ++i) std::cout << jn[i] << "=" << joint_pos_(i) << " ";
                std::cout << "\n[诊断] error  : ";
                for (int i = 0; i < n; ++i) std::cout << jn[i] << "=" << (pos_cur(i) - joint_pos_(i)) << " ";
                std::cout << "\n[诊断] tau_tot: ";
                for (int i = 0; i < n; ++i) std::cout << jn[i] << "=" << tau_to_apply(i) << " ";
                std::cout << "\n";
            }
        }

        // 更新 computed_tau_ 快照（供 PrintDebugInfo / 共享内存 / TAU_TRACK 打印读取）
        {
            std::lock_guard<std::mutex> lock(tau_mutex_);
            computed_tau_ = tau_to_apply;
        }

        static int tau_pd_vs_sent_tick = 0;
        // [TAU_PD_VS_SENT] 默认关闭；需要对比 τ_PD 与 PDO 时：RL_TAU_PD_COMPARE=1（仍每 50 次打印一次）
        const char* tau_pd_cmp_env = std::getenv("RL_TAU_PD_COMPARE");
        const bool print_tau_compare =
            tau_pd_cmp_env && tau_pd_cmp_env[0] == '1' && tau_pd_cmp_env[1] == '\0' &&
            (++tau_pd_vs_sent_tick % 50 == 0);
        VecXf snap_pd(static_cast<int>(count));
        VecXf snap_after_safe(static_cast<int>(count));
        VecXf snap_pdo_equiv(static_cast<int>(count));
        
        for (size_t i = 0; i < count; i++) {
            double torque_nm = tau_to_apply(i);
            const double tau_pd = torque_nm;
            
            // 调试输出：记录计算力矩和实际发送力矩的差异（针对特定关节）
            // static int debug_torque_count = 0;
            // if (debug_torque_count++ % 1000 == 0) {  // 每1秒打印一次
            //     if (i == 1 || i == 2 || i == 10 || i == 11) {
            //         const char* joint_names[] = {
            //             "FL_HipX", "FL_HipY", "FL_Knee",
            //             "FR_HipX", "FR_HipY", "FR_Knee",
            //             "HL_HipX", "HL_HipY", "HL_Knee",
            //             "HR_HipX", "HR_HipY", "HR_Knee"
            //         };
            //         std::cout << "[力矩跟踪] 关节" << i << " (" << joint_names[i] 
            //                   << ") 计算力矩=" << torque_nm << " Nm, "
            //                   << "位置=" << joint_pos_(i) << " rad, "
            //                   << "目标位置=" << pos_cmd_(i) << " rad\n";
            //     }
            // }
            
            // ========== 单腿调试开关检查 ==========
            if (!IsLegEnabled((int)i)) {
                // static int leg_disabled_warn_count[12] = {0};
                // leg_disabled_warn_count[i]++;
                // if (leg_disabled_warn_count[i] % 1000 == 0) {
                //     std::cout << "[单腿开关] 关节" << i << " 所属腿被禁用，力矩被置零\n";
                // }
                torque_nm = 0.0;
            }

            const double tau_before_encoder_urdf_safety = torque_nm;
            
            // ========== 安全检查 1（最高优先级）：编码器硬限位 ==========
            CheckEncoderSafetyLimit((int)i, torque_nm);
            
            // ========== 安全检查 2：URDF 关节角限位 ==========
            CheckPositionLimitAndTorque((int)i, torque_nm);

            const double nm_after_safety = torque_nm;

            // if (RlTorqueTraceEnabled() && IsLegEnabled((int)i) &&
            //     std::abs(tau_before_encoder_urdf_safety - torque_nm) > 0.02) {
            //     static int tr_clip[12] = {0};
            //     if (tr_clip[i]++ % 80 == 0) {
            //         std::cout << std::fixed << std::setprecision(3)
            //                   << "[RL_TORQUE_TRACE] 编码器/URDF安全裁剪 关节" << i
            //                   << " 裁剪前=" << tau_before_encoder_urdf_safety << " Nm → 后=" << torque_nm
            //                   << " Nm (PD原始=" << tau_pd << ")\n";
            //     }
            // }
            (void)tau_before_encoder_urdf_safety;
            
            // 力矩转换：URDF Nm → 驱动器单位
            // 使用 ENCODER_TO_URDF_SIGN 转换方向（URDF 正力矩 → 正/负电机力矩）
            int torque_sign = JOINT_ENCODER_TO_URDF_SIGN[(int)i];
            double rated_torque = GetRatedTorque((int)i);
            double torque_raw = torque_nm * torque_sign * 1000.0 / rated_torque;
            
            // 限制驱动器单位范围（±1000对应±额定力矩）
            int16_t torque_cmd = (int16_t)torque_raw;
            if (torque_cmd > 1000) torque_cmd = 1000;
            if (torque_cmd < -1000) torque_cmd = -1000;

            const double pdo_equiv_nm =
                static_cast<double>(torque_cmd) * rated_torque / 1000.0 * static_cast<double>(torque_sign);

            if (print_tau_compare) {
                const int ii = static_cast<int>(i);
                snap_pd(ii) = static_cast<float>(tau_pd);
                snap_after_safe(ii) = static_cast<float>(nm_after_safety);
                snap_pdo_equiv(ii) = static_cast<float>(pdo_equiv_nm);
            }

            // if (RlTorqueTraceEnabled() && i == 2) {
            //     static int tr_pdo = 0;
            //     if ((tr_pdo++ % 200) == 0) {
            //         std::cout << std::fixed << std::setprecision(3)
            //                   << "[RL_TORQUE_TRACE] FL_Knee 下发 PDO target_torque(±1000=额定)="
            //                   << torque_cmd << " (Nm 回路=" << torque_nm << ")\n";
            //     }
            // }
            
            // ⚠️ 重要说明：
            // 1. 驱动器会根据 ethercat_motor_controller.hpp 中 MAX_TORQUE（见该文件当前数值，如 800≈80% 额定）限制输出
            //    即使发送更大目标力矩，PDO/内部也会钳位到该范围
            // 2. 如果实际力矩远小于MAX_TORQUE允许的值，可能原因：
            //    - 电机速度达到速度限制（MAX_MOTOR_SPEED = 100000）
            //    - 驱动器内部保护（电流限制、温度保护等）
            //    - 电机处于某种保护状态
            // 3. 如果需要更大的力矩，需要增加MAX_TORQUE的值（在ethercat_motor_controller.hpp中）
            //    注意：这里不在这里限制，让驱动器自动限制，以便观察实际限制情况
            
            // 使用映射表：关节索引i → 电机索引
            int motor_idx = GetMotorIndexFromJoint((int)i);
            if (motor_idx >= 0 && motor_idx < (int)motor_count) {
                ec_controller_->SetTargetTorque(motor_idx, torque_cmd);
            }
        }

        if (print_tau_compare && count > 0) {
            static const char* kJn[] = {
                "FL_HipX", "FL_HipY", "FL_Knee",
                "FR_HipX", "FR_HipY", "FR_Knee",
                "HL_HipX", "HL_HipY", "HL_Knee",
                "HR_HipX", "HR_HipY", "HR_Knee"
            };
            float max_abs = 0.f;
            std::cout << std::fixed << std::setprecision(3);
            std::cout << "\n========== [TAU_PD_VS_SENT] τ_PD vs 下发等效Nm (tick=" << tau_pd_vs_sent_tick << ") ==========\n";
            std::cout << "τ_PD: SetJointCommand 中 kp*Δq+kd*Δqd+τff | τ_safe: 单腿关+编码器/URDF裁剪后 | τ_PDO: ±1000量化后的等效Nm\n";
            for (size_t i = 0; i < count; ++i) {
                const int ii = static_cast<int>(i);
                const float d = std::abs(snap_pd(ii) - snap_pdo_equiv(ii));
                max_abs = std::max(max_abs, d);
                const char* name = (i < 12) ? kJn[i] : "?";
                std::cout << "  j" << i << " " << name
                          << ": τ_PD=" << snap_pd(ii)
                          << " | τ_safe=" << snap_after_safe(ii)
                          << " | τ_PDO=" << snap_pdo_equiv(ii)
                          << " | |τ_PD-τ_PDO|=" << d << "\n";
            }
            std::cout << "  max|τ_PD-τ_PDO|=" << max_abs << " Nm"
                      << " (EtherCAT 层 MAX_TORQUE 等若再钳位，实机可能与 τ_PDO 仍有差异)\n";
            std::cout << "================================================================================\n\n";
        }

        // [TAU_TRACK] RL_TAU_TRACK=1：约 50Hz 打印 (τ_comp − τ_fb)；本线程 ~2kHz → 每 40 周期一次
        // τ_comp：ApplyTorqueCommands 重算后的即将下发力矩；τ_fb：本周期 ReadMotorStates 读回的关节力矩
        static int tau_track_tick = 0;
        const char* tau_track_env = std::getenv("RL_TAU_TRACK");
        const bool print_tau_track =
            tau_track_env && tau_track_env[0] == '1' && tau_track_env[1] == '\0' &&
            (++tau_track_tick % 40 == 0);
        if (print_tau_track && count > 0) {
            float max_abs = 0.f;
            std::cout << std::fixed << std::setprecision(3);
            std::cout << "[TAU_TRACK] τ_comp−τ_fb(Nm) tick=" << tau_track_tick;
            for (size_t i = 0; i < count; ++i) {
                const float tc = tau_to_apply(static_cast<int>(i));
                const float tf = joint_tau_(static_cast<int>(i));
                const float d = tc - tf;
                max_abs = std::max(max_abs, std::abs(d));
                std::cout << " j" << i << "=" << d;
            }
            std::cout << " max|Δ|=" << max_abs << "\n";
        }
    }
    
    /**
     * @brief 打印调试信息
     */
    void PrintDebugInfo() {
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_debug_time_);
        
        if (elapsed.count() / 1000.0 < debug_interval_) {
            return;
        }
        
        last_debug_time_ = now;
        
        std::cout << std::fixed << std::setprecision(3);
        std::cout << "\n========== EtherCAT电机状态信息 ==========\n";
        std::cout << "时间戳: " << current_timestamp_ << " 秒\n";
        
        // IMU打印已关闭
        // std::cout << "\n[IMU数据]\n";
        // std::cout << "  RPY (度): " << rpy_(0)*180/M_PI << ", " 
        //           << rpy_(1)*180/M_PI << ", " << rpy_(2)*180/M_PI << "\n";
        // std::cout << "  加速度 (m/s²): " << acc_(0) << ", " << acc_(1) << ", " << acc_(2) << "\n";
        // std::cout << "  角速度 (rad/s): " << omega_body_(0) << ", " 
        //           << omega_body_(1) << ", " << omega_body_(2) << "\n";
        
        // EtherCAT初始化状态
        bool is_init = (ec_controller_ && ec_controller_->IsInitialized());
        size_t motor_count = is_init ? ec_controller_->GetMotorCount() : 0;
        std::cout << "\n[EtherCAT状态]\n";
        std::cout << "  初始化状态: " << (is_init ? "已初始化" : "未初始化") << "\n";
        std::cout << "  电机数量: " << motor_count << "\n";
        
        if (is_init && motor_count > 0) {
            std::cout << "\n[电机详细信息]\n";
            const char* joint_names[] = {
                "FL_HipX", "FL_HipY", "FL_Knee",
                "FR_HipX", "FR_HipY", "FR_Knee",
                "HL_HipX", "HL_HipY", "HL_Knee",
                "HR_HipX", "HR_HipY", "HR_Knee"
            };
            
            for (int i = 0; i < dof_num_; i++) {
                int motor_idx = GetMotorIndexFromJoint(i);
                if (motor_idx < 0 || motor_idx >= (int)motor_count) {
                    continue;
                }
                
                const auto& motor = ec_controller_->GetMotor(motor_idx);
                if (!motor.data) continue;
                const char* enabled_str = (motor.data->cia402_state == STATE_OPERATION_ENABLED) ? "已使能" : 
                                         (motor.data->cia402_state == STATE_FAULT) ? "故障" :
                                         (motor.data->cia402_state == STATE_SWITCH_ON_DISABLED) ? "未使能" : "未知";
                
                double rated_torque = GetRatedTorque(i);
                int torque_sign = JOINT_ENCODER_TO_URDF_SIGN[i];
                double target_torque_nm = motor.target_torque * rated_torque / 1000.0 * torque_sign;
                double actual_torque_nm = motor.data->actual_torque * rated_torque / 1000.0 * torque_sign;
                
                std::cout << "  关节" << i << " (" << joint_names[i] << ") [从站" << motor.slave_num << "]:\n";
                std::cout << "    使能状态: " << enabled_str << " (CiA402状态=" << (int)motor.data->cia402_state << ", 故障=" << (int)motor.data->fault << ")\n";
                std::cout << "    状态字: 0x" << std::hex << std::setw(4) << std::setfill('0') << motor.data->status_word << std::dec << "\n";
                std::cout << "    位置 (rad): " << joint_pos_(i) << " (编码器计数: " << joint_pos_counts_(i) << ")\n";
                std::cout << "    速度 (rad/s): " << std::fixed << std::setprecision(4) << joint_vel_(i) << "\n";
                std::cout << "    目标力矩 (Nm): " << std::fixed << std::setprecision(3) << target_torque_nm << " (驱动器单位: " << motor.target_torque << ")\n";
                std::cout << "    实际力矩 (Nm): " << actual_torque_nm << " (驱动器单位: " << motor.data->actual_torque << ")\n";
                if (std::abs(target_torque_nm) > 0.01) {
                    double error_percent = (actual_torque_nm - target_torque_nm) / target_torque_nm * 100.0;
                    std::cout << "    力矩误差: " << std::fixed << std::setprecision(1) << error_percent << "%\n";
                }
                const int16_t TORQUE_LIMIT_DISPLAY = MAX_TORQUE;
                double max_torque_nm = TORQUE_LIMIT_DISPLAY * rated_torque / 1000.0;
                if (std::abs(motor.target_torque) > TORQUE_LIMIT_DISPLAY) {
                    std::cout << "    ⚠️  目标力矩 (" << std::abs(motor.target_torque) << ") 超过MAX_TORQUE限制 (" 
                              << TORQUE_LIMIT_DISPLAY << ")，驱动器将限制到 " << TORQUE_LIMIT_DISPLAY 
                              << " (对应 " << std::fixed << std::setprecision(3) << max_torque_nm << " Nm)\n";
                }
            }
        }
        
        std::cout << "\n[控制命令]\n";
        std::cout << "  目标位置 (rad): ";
        for (int i = 0; i < std::min(6, dof_num_); i++) {
            std::cout << pos_cmd_(i) << " ";
        }
        std::cout << "\n";
        std::cout << "  计算力矩 (Nm): ";
        for (int i = 0; i < std::min(6, dof_num_); i++) {
            std::cout << computed_tau_(i) << " ";
        }
        std::cout << "\n";
        
        std::cout << "==========================================\n";
    }

public:
    MydogIntegratedHardwareInterface(
        const std::string& robot_name,
        const std::string& imu_port = "/dev/ttyUSB0",
        int imu_baud = 921600,  // 根据实际测试，IMU使用921600波特率
        const std::string& ec_interface = "enp2s0",
        bool debug = true,
        double debug_interval = 5.0,  // 默认5秒打印一次（降低打印频率）
        bool enable_fl = true,  // FL腿启用状态
        bool enable_fr = true,  // FR腿启用状态
        bool enable_hl = true,  // HL腿启用状态
        bool enable_hr = true,  // HR腿启用状态
        bool enable_imu_software_filter = true,  // IMU 软件滤波（加速度低通 + 陀螺偏置）；可用环境变量覆盖
        const std::string& urdf_path = ""  // URDF 路径，用于 Pinocchio 重力补偿；空则自动推断
    ) : RobotInterface(robot_name, 12),
        imu_port_(imu_port),
        imu_baud_(imu_baud),
        imu_fd_(-1),
        ec_interface_(ec_interface),
        ec_controller_(nullptr),
        debug_enabled_(debug),
        debug_interval_(debug_interval)
    {
        std::cout << robot_name << " 使用整合硬件接口\n";
        std::cout << "  IMU串口: " << imu_port_ << " @ " << imu_baud_ << " baud\n";
        std::cout << "  EtherCAT接口: " << ec_interface_ << "\n";

        imu_software_filter_enabled_.store(enable_imu_software_filter, std::memory_order_release);
        if (const char* imu_f = std::getenv("IMU_SOFTWARE_FILTER")) {
            if (imu_f[0] == '0' && imu_f[1] == '\0') {
                imu_software_filter_enabled_.store(false, std::memory_order_release);
            } else if (imu_f[0] == '1' && imu_f[1] == '\0') {
                imu_software_filter_enabled_.store(true, std::memory_order_release);
            }
        }
        std::cout << "  IMU软件滤波: "
                  << (imu_software_filter_enabled_.load(std::memory_order_relaxed) ? "开" : "关")
                  << " (构造参数或环境变量 IMU_SOFTWARE_FILTER=0/1)\n";
        
        // 初始化单腿调试开关
        leg_enabled_[0] = enable_fl;
        leg_enabled_[1] = enable_fr;
        leg_enabled_[2] = enable_hl;
        leg_enabled_[3] = enable_hr;
        
        // 打印单腿调试状态
        std::cout << "\n[单腿调试开关]\n";
        const char* leg_names[] = {"FL", "FR", "HL", "HR"};
        for (int i = 0; i < 4; i++) {
            std::cout << "  " << leg_names[i] << "腿: " << (leg_enabled_[i] ? "启用" : "禁用") << "\n";
        }
        std::cout << "\n";
        
        // 打印关节到从站的映射关系
        std::cout << "[关节到EtherCAT从站映射]\n";
        const char* joint_names[] = {
            "FL_HipX", "FL_HipY", "FL_Knee",
            "FR_HipX", "FR_HipY", "FR_Knee",
            "HL_HipX", "HL_HipY", "HL_Knee",
            "HR_HipX", "HR_HipY", "HR_Knee"
        };
        for (int i = 0; i < 12; i++) {
            std::cout << "  关节" << i << " (" << joint_names[i] << ") → 从站" 
                      << JOINT_TO_SLAVE_MAP[i]
                      << " [方向=" << (int)JOINT_ENCODER_TO_URDF_SIGN[i]
                      << ", 标定enc=" << CALIB_ENCODER_COUNT[i]
                      << ", 标定urdf=" << std::fixed << std::setprecision(2) << CALIB_URDF_RAD[i]
                      << ", 安全enc=[" << SAFETY_ENCODER_MIN[i] << "," << SAFETY_ENCODER_MAX[i] << "]]"
                      << "\n";
        }
        std::cout << "\n";
        
        // 初始化数据结构
        rpy_ = Vec3f::Zero();
        acc_ = Vec3f::Zero();
        omega_body_ = Vec3f::Zero();
        acc_lpf_y_ = Vec3f::Zero();
        gyro_bias_est_ = Vec3f::Zero();
        imu_acc_lpf_initialized_ = false;
        joint_pos_ = VecXf::Zero(dof_num_);
        joint_vel_ = VecXf::Zero(dof_num_);
        joint_tau_ = VecXf::Zero(dof_num_);
        joint_pos_counts_ = VecXf::Zero(dof_num_);
        initial_positions_ = VecXf::Zero(dof_num_);  // 初始位置，在首次读取时设置
        initial_positions_set_.store(false);  // 初始位置未设置
        
        kp_cmd_ = VecXf::Zero(dof_num_);
        kd_cmd_ = VecXf::Zero(dof_num_);
        pos_cmd_ = VecXf::Zero(dof_num_);
        vel_cmd_ = VecXf::Zero(dof_num_);
        tau_ff_ = VecXf::Zero(dof_num_);
        computed_tau_ = VecXf::Zero(dof_num_);
        gc_raw_cached_ = VecXf::Zero(dof_num_);
        gc_cache_valid_ = false;
        
        // 初始化时间戳
        start_time_ = std::chrono::steady_clock::now();
        current_timestamp_ = 0.0;
        last_debug_time_ = start_time_;
        
        // 初始化IMU数据结构
        memset(&hipnuc_raw_, 0, sizeof(hipnuc_raw_));
        
        imu_running_ = false;
        ec_running_ = false;
        
        // ========== 初始化 Pinocchio 重力补偿模型 ==========
        gravity_comp_enabled_ = false;
        gravity_comp_scale_ = 0.3f;
        gravity_comp_directional_ = false;
        for (int t = 0; t < 3; ++t) gravity_comp_scale_type_[t] = -1.0f; // -1 = use global
        
        if (const char* env_en = std::getenv("GRAVITY_COMP_ENABLED")) {
            gravity_comp_enabled_ = !(env_en[0] == '0' && env_en[1] == '\0');
        }
        if (const char* env_sc = std::getenv("GRAVITY_COMP_SCALE")) {
            gravity_comp_scale_ = static_cast<float>(std::atof(env_sc));
            if (gravity_comp_scale_ < 0.0f || gravity_comp_scale_ > 2.0f)
                gravity_comp_scale_ = 1.0f;
        }
        if (const char* e = std::getenv("GRAVITY_COMP_SCALE_HIPX"))
            gravity_comp_scale_type_[0] = std::clamp(static_cast<float>(std::atof(e)), 0.0f, 2.0f);
        if (const char* e = std::getenv("GRAVITY_COMP_SCALE_HIPY"))
            gravity_comp_scale_type_[1] = std::clamp(static_cast<float>(std::atof(e)), 0.0f, 2.0f);
        if (const char* e = std::getenv("GRAVITY_COMP_SCALE_KNEE"))
            gravity_comp_scale_type_[2] = std::clamp(static_cast<float>(std::atof(e)), 0.0f, 2.0f);
        if (const char* e = std::getenv("GRAVITY_COMP_DIRECTIONAL"))
            gravity_comp_directional_ = !(e[0] == '0' && e[1] == '\0');
        
        if (urdf_path.empty()) {
            urdf_path_ = std::string(__FILE__);
            auto pos = urdf_path_.rfind('/');
            if (pos != std::string::npos) {
                urdf_path_ = urdf_path_.substr(0, pos);
            }
            urdf_path_ += "/../../../description/dog_4.3.urdf";
        } else {
            urdf_path_ = urdf_path;
        }
        
        if (gravity_comp_enabled_) {
            try {
                pinocchio::urdf::buildModel(urdf_path_,
                                            pinocchio::JointModelFreeFlyer(),
                                            pin_model_);
                pin_model_.gravity.linear() << 0.0, 0.0, -9.81;
                pin_data_ = pinocchio::Data(pin_model_);
                pin_q_ = pinocchio::neutral(pin_model_);
                pin_v_ = Eigen::VectorXd::Zero(pin_model_.nv);
                pin_a_ = Eigen::VectorXd::Zero(pin_model_.nv);
                
                // 查找足端帧 ID
                const char* foot_names[4] = {"FL_FOOT", "FR_FOOT", "HL_FOOT", "HR_FOOT"};
                for (int f = 0; f < 4; ++f) {
                    foot_frame_ids_[f] = pin_model_.getFrameId(foot_names[f]);
                }

                // 计算总质量
                total_mass_ = 0.0;
                for (int j = 0; j < pin_model_.njoints; ++j)
                    total_mass_ += pin_model_.inertias[j].mass();

                // 初始化外力向量（njoints 个零力）
                pin_fext_.assign(static_cast<size_t>(pin_model_.njoints), pinocchio::Force::Zero());

                std::cout << "[重力补偿] Pinocchio 模型加载成功: " << urdf_path_ << "\n"
                          << "  nq=" << pin_model_.nq << " nv=" << pin_model_.nv
                          << " njoints=" << pin_model_.njoints
                          << " total_mass=" << total_mass_ << " kg\n"
                          << "  scale=" << gravity_comp_scale_
                          << " directional=" << gravity_comp_directional_
                          << " type_scale=[HipX="
                          << (gravity_comp_scale_type_[0] < 0 ? gravity_comp_scale_ : gravity_comp_scale_type_[0])
                          << ",HipY="
                          << (gravity_comp_scale_type_[1] < 0 ? gravity_comp_scale_ : gravity_comp_scale_type_[1])
                          << ",Knee="
                          << (gravity_comp_scale_type_[2] < 0 ? gravity_comp_scale_ : gravity_comp_scale_type_[2])
                          << "]\n";
                for (int j = 1; j < pin_model_.njoints; ++j) {
                    std::cout << "  pin joint[" << j << "]: " << pin_model_.names[j] << "\n";
                }
                for (int f = 0; f < 4; ++f) {
                    std::cout << "  foot[" << f << "] " << foot_names[f]
                              << " frame_id=" << foot_frame_ids_[f]
                              << " parent_joint=" << pin_model_.frames[foot_frame_ids_[f]].parentJoint << "\n";
                }
                pin_model_loaded_ = true;
            } catch (const std::exception& e) {
                std::cerr << "[重力补偿] Pinocchio 加载失败: " << e.what()
                          << "\n  URDF路径: " << urdf_path_
                          << "\n  已禁用重力补偿\n";
                gravity_comp_enabled_ = false;
                pin_model_loaded_ = false;
            }
        } else {
            std::cout << "[重力补偿] 已禁用 (GRAVITY_COMP_ENABLED=0)\n";
        }
        
        // ========== 初始化摩擦补偿参数 ==========
        // HipX/HipY (84 Nm 额定): 默认库仑 1.5 Nm, 粘性 0.3 Nm·s/rad
        // Knee (180 Nm 额定):     默认库仑 3.0 Nm, 粘性 0.5 Nm·s/rad
        // 这些是保守初始值，需要根据真机实测调整
        const float default_coulomb_hip  = 1.5f;
        const float default_coulomb_knee = 3.0f;
        const float default_viscous_hip  = 0.3f;
        const float default_viscous_knee = 0.5f;
        for (int i = 0; i < 12; ++i) {
            bool is_knee = (i % 3 == 2);
            friction_coulomb_[i] = is_knee ? default_coulomb_knee : default_coulomb_hip;
            friction_viscous_[i] = is_knee ? default_viscous_knee : default_viscous_hip;
        }
        friction_vel_threshold_ = 0.1f;
        friction_comp_enabled_ = false;
        
        if (const char* env = std::getenv("FRICTION_COMP_ENABLED")) {
            friction_comp_enabled_ = !(env[0] == '0' && env[1] == '\0');
        }
        if (const char* env = std::getenv("FRICTION_COULOMB_HIP")) {
            float v = static_cast<float>(std::atof(env));
            if (v >= 0.0f && v <= 20.0f) {
                for (int i = 0; i < 12; ++i) if (i % 3 != 2) friction_coulomb_[i] = v;
            }
        }
        if (const char* env = std::getenv("FRICTION_COULOMB_KNEE")) {
            float v = static_cast<float>(std::atof(env));
            if (v >= 0.0f && v <= 20.0f) {
                for (int i = 0; i < 12; ++i) if (i % 3 == 2) friction_coulomb_[i] = v;
            }
        }
        if (const char* env = std::getenv("FRICTION_VISCOUS_HIP")) {
            float v = static_cast<float>(std::atof(env));
            if (v >= 0.0f && v <= 10.0f) {
                for (int i = 0; i < 12; ++i) if (i % 3 != 2) friction_viscous_[i] = v;
            }
        }
        if (const char* env = std::getenv("FRICTION_VISCOUS_KNEE")) {
            float v = static_cast<float>(std::atof(env));
            if (v >= 0.0f && v <= 10.0f) {
                for (int i = 0; i < 12; ++i) if (i % 3 == 2) friction_viscous_[i] = v;
            }
        }
        if (const char* env = std::getenv("FRICTION_VEL_THRESHOLD")) {
            float v = static_cast<float>(std::atof(env));
            if (v > 0.01f && v <= 2.0f) friction_vel_threshold_ = v;
        }
        
        std::cout << "[摩擦补偿] " << (friction_comp_enabled_ ? "已启用" : "已禁用")
                  << " coulomb_hip=" << friction_coulomb_[0]
                  << " coulomb_knee=" << friction_coulomb_[2]
                  << " viscous_hip=" << friction_viscous_[0]
                  << " viscous_knee=" << friction_viscous_[2]
                  << " vel_threshold=" << friction_vel_threshold_ << "\n";
    }
    
    ~MydogIntegratedHardwareInterface() {
        Stop();
    }
    
    /** 首帧编码器是否已采样（用于限位门控；复位程序应等待其为 true） */
    bool IsInitialEncoderReady() const { return initial_positions_set_.load(std::memory_order_relaxed); }
    
    virtual void Start() override {
        std::cout << "[硬件接口] 启动...\n";
        
        // 启动IMU线程
        imu_running_ = true;
        imu_thread_ = std::thread(&MydogIntegratedHardwareInterface::ImuThreadFunc, this);
        
        // 启动EtherCAT线程（控制器会在线程中初始化）
        ec_running_ = true;
        ec_thread_ = std::thread(&MydogIntegratedHardwareInterface::EcThreadFunc, this);
        
        // 等待EtherCAT初始化完成（12 从站 PDO/进 OP 可能需 1～3 分钟，不能只用 5s）
        std::cout << "[硬件接口] 等待EtherCAT初始化（最多约 3 分钟）...\n";
        int wait_count = 0;
        constexpr int kMaxEcInitWaitIterations = 1800;  // 100ms * 1800 = 180s
        while ((!ec_controller_ || !ec_controller_->IsInitialized()) && wait_count < kMaxEcInitWaitIterations) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            wait_count++;
            if (wait_count % 100 == 0) {
                std::cout << "[硬件接口] 仍在等待 EtherCAT... " << (wait_count / 10) << " s\n";
            }
        }
        
        if (ec_controller_ && ec_controller_->IsInitialized()) {
            std::cout << "[硬件接口] EtherCAT初始化完成\n";
        } else {
            std::cerr << "[硬件接口警告] EtherCAT初始化超时\n";
        }
        
        std::cout << "[硬件接口] 启动完成\n";
    }
    
    virtual void Stop() override {
        std::cout << "[硬件接口] 停止...\n";
        
        ec_running_ = false;
        imu_running_ = false;
        
        if (ec_thread_.joinable()) {
            ec_thread_.join();
        }
        if (imu_thread_.joinable()) {
            imu_thread_.join();
        }
        
        if (ec_controller_) {
            ec_controller_->Stop();
            ec_controller_.reset();
        }
        
        std::cout << "[硬件接口] 已停止\n";
    }
    
    virtual double GetInterfaceTimeStamp() override {
        return current_timestamp_;
    }
    
    virtual VecXf GetJointPosition() override {
        return joint_pos_;
    }
    
    virtual VecXf GetJointVelocity() override {
        return joint_vel_;
    }
    
    virtual VecXf GetJointTorque() override {
        return joint_tau_;
    }
    
    virtual Vec3f GetImuRpy() override {
        std::lock_guard<std::mutex> lock(imu_mutex_);
        return rpy_;
    }
    
    virtual Vec3f GetImuAcc() override {
        std::lock_guard<std::mutex> lock(imu_mutex_);
        return acc_;
    }
    
    virtual Vec3f GetImuOmega() override {
        std::lock_guard<std::mutex> lock(imu_mutex_);
        return omega_body_;
    }

    /** 是否启用 IMU 软件滤波（加速度低通 + 陀螺偏置）；关闭后与解码直出一致。切换后会请求滤波状态复位。 */
    void SetImuSoftwareFilterEnabled(bool enable) {
        imu_software_filter_enabled_.store(enable, std::memory_order_release);
        imu_filter_need_reset_.store(true, std::memory_order_release);
    }

    bool ImuSoftwareFilterEnabled() const {
        return imu_software_filter_enabled_.load(std::memory_order_relaxed);
    }
    
    virtual VecXf GetContactForce() override {
        return VecXf::Zero(4);
    }
    
    void SetGravityCompEnabled(bool en) {
        if (en && !pin_model_loaded_) {
            std::cerr << "[重力补偿] 模型未加载，忽略 SetGravityCompEnabled(true)\n";
            return;
        }
        gravity_comp_enabled_ = en;
    }
    bool GetGravityCompEnabled() const  { return gravity_comp_enabled_; }
    void SetGravityCompScale(float s)   { gravity_comp_scale_ = s; }
    float GetGravityCompScale() const   { return gravity_comp_scale_; }
    
    void SetFrictionCompEnabled(bool en) { friction_comp_enabled_ = en; }
    bool GetFrictionCompEnabled() const  { return friction_comp_enabled_; }
    void SetFrictionCoulomb(int joint_idx, float val) {
        if (joint_idx >= 0 && joint_idx < 12) friction_coulomb_[joint_idx] = val;
    }
    void SetFrictionViscous(int joint_idx, float val) {
        if (joint_idx >= 0 && joint_idx < 12) friction_viscous_[joint_idx] = val;
    }
    void SetFrictionVelThreshold(float val) { if (val > 0.0f) friction_vel_threshold_ = val; }
    
    /**
     * @brief 设置关节命令（位置到力矩转换）
     * @param input 5列矩阵：[kp, goal_pos, kd, goal_joint_vel, tau_ff]
     * 
     * 使用mujoco_simulation.py中的公式：
     * τ = kp*(q_d - q) + kd*(dq_d - dq) + τ_ff
     */
    virtual void SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) override {
        // 目标：RL 目标约 50Hz 写入（本函数）；真正的 PD+门控+摩擦 在 ApplyTorqueCommands(~1kHz)
        // 里用最新 joint_pos_/joint_vel_ 重算，避免“两次策略之间力矩零阶保持”的问题。
        //
        // 本函数仅：
        //   1) 把 setpoints(kp, goal_pos, kd, goal_vel, tau_ff) 钳位限位后缓存（tau_mutex_ 保护）。
        //   2) 若启用 Pinocchio 重力补偿，按当前 IMU/关节角算出每关节 gc_raw（含 gravity_comp_scale_），
        //      缓存到 gc_raw_cached_；1kHz 侧再配合最新 pd_err 做方向门控再叠加。

        VecXf kp_new(dof_num_), pos_new(dof_num_), kd_new(dof_num_), vel_new(dof_num_), ff_new(dof_num_);
        for (int i = 0; i < dof_num_; i++) {
            kp_new(i) = input(i, 0);

            // 策略输出的目标位置直接使用（URDF 坐标系，与 joint_pos_ 一致）
            double raw_pos_cmd = static_cast<double>(input(i, 1));

            // ========== RL 输出安全限位（强制钳位到 URDF 范围）==========
            if (i < 12) {
                double q_urdf_cmd = raw_pos_cmd + JOINT_URDF_ZERO_OFFSET_RAD[i];
                double clamped = std::clamp(q_urdf_cmd, URDF_JOINT_LOWER_RAD[i], URDF_JOINT_UPPER_RAD[i]);

                double violation = std::abs(q_urdf_cmd - clamped);
                if (violation > 0.05) {
                    static int rl_violation_log[12] = {0};
                    if (rl_violation_log[i]++ % 500 == 0) {
                        // std::cerr << "[RL超限] 关节" << i << " RL输出=" << std::fixed
                        //           << std::setprecision(3) << q_urdf_cmd << " rad 超出URDF范围["
                        //           << URDF_JOINT_LOWER_RAD[i] << ", " << URDF_JOINT_UPPER_RAD[i]
                        //           << "] 已钳位到 " << clamped << "\n";
                    }
                }
                pos_new(i) = static_cast<float>(clamped - JOINT_URDF_ZERO_OFFSET_RAD[i]);
            } else {
                pos_new(i) = static_cast<float>(raw_pos_cmd);
            }

            kd_new(i) = input(i, 2);
            vel_new(i) = input(i, 3);
            ff_new(i) = input(i, 4);
        }

        // ========== Pinocchio 含地面反力的完整静态重力补偿（只算 raw，门控放到 1kHz）==========
        VecXf gc_raw_new = VecXf::Zero(dof_num_);
        bool gc_valid_new = false;
        if (gravity_comp_enabled_ && pin_model_loaded_ &&
            static_cast<int>(pin_q_.size()) == pin_model_.nq && pin_model_.nv >= 18) {
            Vec3f rpy = GetImuRpy();
            const Mat3f R_base = functions::RpyToRm(rpy);
            const Eigen::Quaternionf qf(R_base);
            pin_q_.head<3>().setZero();
            pin_q_(3) = static_cast<double>(qf.x());
            pin_q_(4) = static_cast<double>(qf.y());
            pin_q_(5) = static_cast<double>(qf.z());
            pin_q_(6) = static_cast<double>(qf.w());
            for (int i = 0; i < 12; ++i)
                pin_q_(7 + i) = GetJointAngleUrdf(i);

            pinocchio::forwardKinematics(pin_model_, pin_data_, pin_q_);
            pinocchio::updateFramePlacements(pin_model_, pin_data_);

            pinocchio::computeGeneralizedGravity(pin_model_, pin_data_, pin_q_);
            const double G_fz = total_mass_ * 9.81;
            const double G_mx = pin_data_.g(3);
            const double G_my = pin_data_.g(4);

            Eigen::Matrix<double, 3, 4> A_contact;
            Eigen::Vector3d b_contact(G_fz, G_mx, G_my);
            Eigen::Vector3d p_feet[4];
            for (int fi = 0; fi < 4; ++fi) {
                p_feet[fi] = pin_data_.oMf[foot_frame_ids_[fi]].translation();
                A_contact(0, fi) = 1.0;
                A_contact(1, fi) = -p_feet[fi](1);
                A_contact(2, fi) =  p_feet[fi](0);
            }
            Eigen::Vector4d Fz_feet = A_contact.completeOrthogonalDecomposition().solve(b_contact);
            for (int fi = 0; fi < 4; ++fi)
                if (Fz_feet(fi) < 0.0) Fz_feet(fi) = 0.0;

            for (auto& f : pin_fext_) f.setZero();
            for (int fi = 0; fi < 4; ++fi) {
                const auto fid = foot_frame_ids_[fi];
                const auto pj = pin_model_.frames[fid].parentJoint;
                const Eigen::Vector3d F(0.0, 0.0, Fz_feet(fi));
                pinocchio::Force f_world;
                f_world.linear()  = F;
                f_world.angular() = p_feet[fi].cross(F);
                pin_fext_[static_cast<size_t>(pj)] += pin_data_.oMi[static_cast<size_t>(pj)].actInv(f_world);
            }
            pinocchio::rnea(pin_model_, pin_data_, pin_q_, pin_v_, pin_a_, pin_fext_);

            for (int i = 0; i < 12; ++i) {
                const int joint_type = i % 3;  // 0=HipX, 1=HipY, 2=Knee
                const float scale = (gravity_comp_scale_type_[joint_type] >= 0.0f)
                                    ? gravity_comp_scale_type_[joint_type]
                                    : gravity_comp_scale_;
                gc_raw_new(i) = static_cast<float>(pin_data_.tau(6 + i)) * scale;
            }
            gc_valid_new = true;
        }

        // 把 setpoints 和 gc_raw 原子地交付给 1kHz 侧
        {
            std::lock_guard<std::mutex> lock(tau_mutex_);
            kp_cmd_ = kp_new;
            pos_cmd_ = pos_new;
            kd_cmd_ = kd_new;
            vel_cmd_ = vel_new;
            tau_ff_ = ff_new;
            gc_raw_cached_ = gc_raw_new;
            gc_cache_valid_ = gc_valid_new;
        }

        joint_cmd_ = input;

        // 打印调试信息（已注释掉，打印太频繁）
        // if (debug_enabled_) {
        //     PrintDebugInfo();
        // }
    }
    
    /**
     * @brief 设置腿的启用状态（用于单腿调试）
     * @param leg_idx 腿索引：0=FL, 1=FR, 2=HL, 3=HR
     * @param enabled true=启用，false=禁用
     */
    void SetLegEnabled(int leg_idx, bool enabled) {
        if (leg_idx >= 0 && leg_idx < 4) {
            std::lock_guard<std::mutex> lock(leg_enabled_mutex_);
            leg_enabled_[leg_idx] = enabled;
            const char* leg_names[] = {"FL", "FR", "HL", "HR"};
            printf("[单腿调试] %s腿已%s\n", leg_names[leg_idx], enabled ? "启用" : "禁用");
        }
    }
    
    /**
     * @brief 获取腿的启用状态
     * @param leg_idx 腿索引：0=FL, 1=FR, 2=HL, 3=HR
     * @return true=启用，false=禁用
     */
    bool GetLegEnabled(int leg_idx) const {
        if (leg_idx >= 0 && leg_idx < 4) {
            std::lock_guard<std::mutex> lock(leg_enabled_mutex_);
            return leg_enabled_[leg_idx];
        }
        return false;
    }
    
    /**
     * @brief 启用所有腿
     */
    void EnableAllLegs() {
        for (int i = 0; i < 4; i++) {
            SetLegEnabled(i, true);
        }
    }
    
    /**
     * @brief 禁用所有腿
     */
    void DisableAllLegs() {
        for (int i = 0; i < 4; i++) {
            SetLegEnabled(i, false);
        }
    }
    
    /**
     * @brief 只启用指定的腿（禁用其他腿）
     * @param leg_idx 要启用的腿索引：0=FL, 1=FR, 2=HL, 3=HR
     */
    void EnableOnlyLeg(int leg_idx) {
        for (int i = 0; i < 4; i++) {
            SetLegEnabled(i, (i == leg_idx));
        }
    }
};

} // namespace interface

#endif // MYDOG_INTEGRATED_HARDWARE_INTERFACE_HPP_
