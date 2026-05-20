/**
 * @file rl_control_state_onnx.hpp
 * @brief rl policy runnning state using onnx
 * @author Bo (Percy) Peng
 * @version 1.0
 * @date 2025-08-10
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */




#ifndef RL_CONTROL_STATE_ONNX_HPP_
#define RL_CONTROL_STATE_ONNX_HPP_

#include "state_base.h"
#include "policy_runner_base.hpp"
#include "Mydog_test_policy_runner_onnx.hpp"
#include "quardLeg_defines.h"
#include "../utils/coordinate_transform.hpp"
#include <iomanip>
#include <cstdlib>  // for getenv
#include <mutex>
#include <algorithm>



class RLControlStateONNX : public StateBase
{
private:
    RobotBasicState rbs_;
    /** 主线程 UpdateRobotObservation 写、PolicyRunner 读，必须同锁避免数据竞争 */
    std::mutex rbs_mutex_;
    int state_run_cnt_;

    std::shared_ptr<PolicyRunnerBase> policy_ptr_;
    std::shared_ptr<MydogTestPolicyRunnerONNX> test_policy_;


    
    std::thread run_policy_thread_;
    bool start_flag_ = true;

    float policy_cost_time_ = 1;
    Vec3f smoothed_cmd_vel_ = Vec3f::Zero();
    bool cmd_vel_initialized_ = false;
    
    // 调试相关
    static bool enable_debug_output_;  // 是否启用调试输出（可通过环境变量控制）
    static int debug_print_counter_;   // 调试打印计数器
    static const int DEBUG_PRINT_INTERVAL_ = 50;  // 每50次策略调用打印一次（约每0.5秒）

    void UpdateRobotObservation(){
        std::lock_guard<std::mutex> lock(rbs_mutex_);
        rbs_.base_rpy     = ri_ptr_->GetImuRpy();
        //rbs_.base_rpy = {0,0,0};
        rbs_.base_rot_mat = RpyToRm(rbs_.base_rpy);
        rbs_.projected_gravity = RmToProjectedGravity(rbs_.base_rot_mat);
        rbs_.base_omega   = ri_ptr_->GetImuOmega();
        //rbs_.base_omega={0,0,0};
        rbs_.base_acc     = ri_ptr_->GetImuAcc();
        //rbs_.base_acc = {0,0,0};
        rbs_.joint_pos    = ri_ptr_->GetJointPosition();
        rbs_.joint_vel    = ri_ptr_->GetJointVelocity();
        rbs_.joint_tau    = ri_ptr_->GetJointTorque();

        


        copy_robo_state_to_shared_memory(rbs_, 12);//
        //wangchang：获取的状态是否也应该减去offset??因为这个rbs_是给策略用的，
        //如果不减去offset，策略就会认为HipY在1.4的位置，而不是-0.8的位置，这样可能导致策略输出的动作不正确。所以这里获取状态后也应该减去offset，使得策略看到的状态与训练时一致。
        // const float hipy_offset = -coordinate_transform::kHipYOffsetRad;
        // rbs_.joint_pos(1) += hipy_offset;   // FL_HipY
        // rbs_.joint_pos(4) += hipy_offset;   // FR_HipY
        // rbs_.joint_pos(7) += hipy_offset;   // HL_HipY
        // rbs_.joint_pos(10) += hipy_offset;  // HR_HipY

        
        // 旧逻辑（保留）：不做平滑，直接使用键盘命令
        // rbs_.cmd_vel_normlized = Vec3f(uc_ptr_->GetUserCommand().forward_vel_scale,
        //                                uc_ptr_->GetUserCommand().side_vel_scale,
        //                                uc_ptr_->GetUserCommand().turnning_vel_scale);

        // 新逻辑：命令平滑，降低步进输入带来的突变
        auto user_cmd = uc_ptr_->GetUserCommand();
        Vec3f cmd_vel_input(user_cmd.forward_vel_scale,
                            user_cmd.side_vel_scale,
                            user_cmd.turnning_vel_scale);
        if(!cmd_vel_initialized_){
            smoothed_cmd_vel_ = cmd_vel_input;
            cmd_vel_initialized_ = true;
        } else {
            Eigen::Vector3f vel_delta = cmd_vel_input - smoothed_cmd_vel_;
            // 旧逻辑（保留）：0.02f, 0.02f, 0.02f（约40ms到满档）
            // const Eigen::Vector3f vel_delta_limit(0.02f, 0.02f, 0.02f);
            // 新逻辑：降低命令斜率，约200~300ms到目标，减少“前跳/侧翻”
            const Eigen::Vector3f vel_delta_limit(0.003f, 0.0025f, 0.003f);
            for(int i = 0; i < 3; ++i){
                if(std::fabs(vel_delta(i)) > vel_delta_limit(i)){
                    vel_delta(i) = Sign(vel_delta(i)) * vel_delta_limit(i);
                }
            }
            smoothed_cmd_vel_ += vel_delta;
        }
        rbs_.cmd_vel_normlized = smoothed_cmd_vel_;
        
    }

    void PrintPolicyDebugInfo(const RobotAction& ra, const RobotBasicState& obs_snap) {
        if (!enable_debug_output_) {
            // 只在第一次调用时打印一次，确认函数被调用但调试未启用
            static bool first_call = true;
            if (first_call) {
                std::cout << "[RL调试] PrintPolicyDebugInfo被调用，但调试输出未启用（enable_debug_output_=false）\n";
                first_call = false;
            }
            return;
        }
        
        debug_print_counter_++;
        if (debug_print_counter_ % DEBUG_PRINT_INTERVAL_ != 0) return;
        
        std::cout << std::fixed << std::setprecision(4);
        std::cout << "\n========== RL策略调试信息 ==========\n";
        std::cout << "策略调用次数: " << debug_print_counter_ << "\n";
        std::cout << "推理耗时: " << policy_cost_time_ << " ms\n\n";
        
        // 用户命令
        std::cout << "[用户命令]\n";
        std::cout << "  前进速度 (归一化): " << obs_snap.cmd_vel_normlized(0) 
                  << " (实际: " << obs_snap.cmd_vel_normlized(0) * 0.8 << " m/s)\n";
        std::cout << "  侧移速度 (归一化): " << obs_snap.cmd_vel_normlized(1) 
                  << " (实际: " << obs_snap.cmd_vel_normlized(1) * 0.8 << " m/s)\n";
        std::cout << "  转向速度 (归一化): " << obs_snap.cmd_vel_normlized(2) 
                  << " (实际: " << obs_snap.cmd_vel_normlized(2) * 0.8 << " rad/s)\n";
        
        // 命令状态提示
        if (std::abs(obs_snap.cmd_vel_normlized(0)) > 0.01) {
            std::cout << "  ⚠️  有前进/后退命令，策略应该响应\n";
        }
        if (std::abs(obs_snap.cmd_vel_normlized(1)) > 0.01) {
            std::cout << "  ⚠️  有侧移命令，注意稳定性\n";
        }
        if (std::abs(obs_snap.cmd_vel_normlized(2)) > 0.01) {
            std::cout << "  ⚠️  有转向命令\n";
        }
        std::cout << "\n";
        
        // IMU状态
        std::cout << "[IMU状态]\n";
        std::cout << "  RPY (度): [" << obs_snap.base_rpy(0)*180/M_PI << ", " 
                  << obs_snap.base_rpy(1)*180/M_PI << ", " << obs_snap.base_rpy(2)*180/M_PI << "]\n";
        std::cout << "  角速度 (rad/s): [" << obs_snap.base_omega(0) << ", " 
                  << obs_snap.base_omega(1) << ", " << obs_snap.base_omega(2) << "]\n";
        std::cout << "  投影重力: [" << obs_snap.projected_gravity(0) << ", " 
                  << obs_snap.projected_gravity(1) << ", " << obs_snap.projected_gravity(2) << "]\n\n";
        
        // 策略输出（目标位置）
        std::cout << "[策略输出 - 目标位置 (rad)]\n";
        const char* joint_names[] = {
            "FL_HipX", "FL_HipY", "FL_Knee",
            "FR_HipX", "FR_HipY", "FR_Knee",
            "HL_HipX", "HL_HipY", "HL_Knee",
            "HR_HipX", "HR_HipY", "HR_Knee"
        };
        for (int i = 0; i < 12; i++) {
            std::cout << "  " << joint_names[i] << ": " << ra.goal_joint_pos(i);
            if ((i + 1) % 3 == 0) std::cout << "\n";
        }
        std::cout << "  ℹ️  说明：策略输出为 URDF 坐标系（与仿真一致）\n";
        std::cout << "  ℹ️  新标定后 joint_pos_ 和策略输出均在 URDF 坐标系，无需 sign_flip\n\n";
        
        // 当前关节状态
        std::cout << "[当前关节状态]\n";
        std::cout << "位置 (rad) [URDF坐标系]:\n";
        for (int i = 0; i < 12; i++) {
            std::cout << "  " << joint_names[i] << ": " << obs_snap.joint_pos(i);
            if ((i + 1) % 3 == 0) std::cout << "\n";
        }
        std::cout << "速度 (rad/s):\n";
        for (int i = 0; i < 12; i++) {
            std::cout << "  " << joint_names[i] << ": " << obs_snap.joint_vel(i);
            if ((i + 1) % 3 == 0) std::cout << "\n";
        }
        std::cout << "力矩 (Nm):\n";
        for (int i = 0; i < 12; i++) {
            std::cout << "  " << joint_names[i] << ": " << obs_snap.joint_tau(i);
            if ((i + 1) % 3 == 0) std::cout << "\n";
        }
        std::cout << "\n";
        
        // 位置误差（目标 - 实际）
        // 注意：这里显示的是策略原始输出与实际位置的误差（坐标系不一致）
        // 实际在 SetJointCommand 中，策略输出会应用 sign_flip，然后才计算力矩
        std::cout << "[位置误差 (目标 - 实际, rad)]\n";
        std::cout << "  ⚠️  注意：这里显示的是策略原始输出（未应用sign_flip）与实际位置（已应用sign_flip）的误差\n";
        std::cout << "  ℹ️  实际力矩计算时，策略输出会在 SetJointCommand 中应用 sign_flip，使坐标系一致\n";
        for (int i = 0; i < 12; i++) {
            float pos_error = ra.goal_joint_pos(i) - obs_snap.joint_pos(i);
            std::cout << "  " << joint_names[i] << ": " << pos_error;
            if ((i + 1) % 3 == 0) std::cout << "\n";
        }
        std::cout << "\n";
        
        // 控制参数
        std::cout << "[控制参数]\n";
        std::cout << "  Kp: " << ra.kp(0) << " (所有关节相同)\n";
        std::cout << "  Kd: " << ra.kd(0) << " (所有关节相同)\n";
        std::cout << "\n";
        
        // ========== 策略意图分析 ==========
        std::cout << "========== 策略意图分析 ==========\n";
        
        // 命令响应检查
        float forward_cmd = obs_snap.cmd_vel_normlized(0);
        float side_cmd = obs_snap.cmd_vel_normlized(1);
        float turn_cmd = obs_snap.cmd_vel_normlized(2);
        
        if (std::abs(forward_cmd) > 0.01 || std::abs(side_cmd) > 0.01 || std::abs(turn_cmd) > 0.01) {
            std::cout << "[命令响应检查]\n";
            if (std::abs(forward_cmd) > 0.01) {
                std::cout << "  前进命令: " << forward_cmd;
                // 检查HipX关节是否有响应（前进主要影响HipX）
                float hipx_change = std::abs(ra.goal_joint_pos(0) - obs_snap.joint_pos(0)) + 
                                     std::abs(ra.goal_joint_pos(3) - obs_snap.joint_pos(3)) +
                                     std::abs(ra.goal_joint_pos(6) - obs_snap.joint_pos(6)) +
                                     std::abs(ra.goal_joint_pos(9) - obs_snap.joint_pos(9));
                if (hipx_change > 0.1) {
                    std::cout << " ✓ HipX关节有响应\n";
                } else {
                    std::cout << " ✗ HipX关节响应不足（变化: " << hipx_change << "）\n";
                }
            }
            if (std::abs(side_cmd) > 0.01) {
                std::cout << "  侧移命令: " << side_cmd;
                // 检查HipY关节是否有响应（侧移主要影响HipY）
                float hipy_change = std::abs(ra.goal_joint_pos(1) - obs_snap.joint_pos(1)) + 
                                     std::abs(ra.goal_joint_pos(4) - obs_snap.joint_pos(4)) +
                                     std::abs(ra.goal_joint_pos(7) - obs_snap.joint_pos(7)) +
                                     std::abs(ra.goal_joint_pos(10) - obs_snap.joint_pos(10));
                if (hipy_change > 0.1) {
                    std::cout << " ✓ HipY关节有响应\n";
                } else {
                    std::cout << " ✗ HipY关节响应不足（变化: " << hipy_change << "）\n";
                }
            }
            if (std::abs(turn_cmd) > 0.01) {
                std::cout << "  转向命令: " << turn_cmd << "\n";
            }
            std::cout << "\n";
        }
        
        // 1. 整体运动意图（基于用户命令）
        std::cout << "[整体运动意图]\n";
        
        if (std::abs(forward_cmd) < 0.01 && std::abs(side_cmd) < 0.01 && std::abs(turn_cmd) < 0.01) {
            std::cout << "  🐕 策略意图：保持平稳/站立\n";
        } else {
            std::cout << "  🐕 策略意图：";
            if (forward_cmd > 0.01) std::cout << " 前进(" << forward_cmd << ")";
            if (forward_cmd < -0.01) std::cout << " 后退(" << forward_cmd << ")";
            if (side_cmd > 0.01) std::cout << " 右移(" << side_cmd << ")";
            if (side_cmd < -0.01) std::cout << " 左移(" << side_cmd << ")";
            if (turn_cmd > 0.01) std::cout << " 右转(" << turn_cmd << ")";
            if (turn_cmd < -0.01) std::cout << " 左转(" << turn_cmd << ")";
            std::cout << "\n";
        }
        
        // 2. 姿态稳定性（基于RPY角度）
        float roll_deg = obs_snap.base_rpy(0) * 180.0 / M_PI;
        float pitch_deg = obs_snap.base_rpy(1) * 180.0 / M_PI;
        std::cout << "  📊 当前姿态：Roll=" << roll_deg << "°, Pitch=" << pitch_deg << "°\n";
        if (std::abs(roll_deg) < 5.0 && std::abs(pitch_deg) < 5.0) {
            std::cout << "  ✅ 姿态稳定\n";
        } else {
            std::cout << "  ⚠️  姿态需要调整\n";
        }
        std::cout << "\n";
        
        // 3. 各腿运动方向分析（上/下，基于IMU z轴）
        // 注意：需要应用sign_flip来计算正确的位置误差
        // 获取sign_flip映射（需要访问硬件接口，这里先简化处理）
        std::cout << "[各腿运动方向分析]\n";
        std::cout << "  说明：基于位置误差判断关节运动方向（上/下，IMU z轴正方向为上）\n";
        std::cout << "  格式：关节名[误差(rad)] → 方向\n\n";
        
        // 腿名称和对应的关节索引
        const char* leg_names[] = {"FL(左前)", "FR(右前)", "HL(左后)", "HR(右后)"};
        int leg_joint_indices[4][3] = {
            {0, 1, 2},   // FL: HipX, HipY, Knee
            {3, 4, 5},   // FR: HipX, HipY, Knee
            {6, 7, 8},   // HL: HipX, HipY, Knee
            {9, 10, 11}  // HR: HipX, HipY, Knee
        };
        const char* joint_names_short[] = {"HipX", "HipY", "Knee"};
        
        // sign_flip映射（从硬件接口复制，用于计算正确的位置误差）
        //int sign_flip_map[12] = {-1, 1, -1, 1, 1, 1, -1, 1, 1, -1, -1, -1};
        int sign_flip_map[12] = {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
        for (int leg = 0; leg < 4; leg++) {
            std::cout << "  " << leg_names[leg] << "腿:\n";
            
            // 计算应用sign_flip后的位置误差（与实际力矩计算一致）
            float leg_vertical_error = 0.0;  // HipY和Knee的垂直方向误差总和
            
            for (int j = 0; j < 3; j++) {
                int joint_idx = leg_joint_indices[leg][j];
                // 策略输出应用sign_flip后的目标位置
                float goal_pos_flipped = ra.goal_joint_pos(joint_idx) * sign_flip_map[joint_idx];
                // 实际位置已经应用了sign_flip
                float actual_pos = obs_snap.joint_pos(joint_idx);
                // 位置误差（应用sign_flip后）
                float pos_error = goal_pos_flipped - actual_pos;
                
                // 判断运动方向
                std::string direction = "";
                if (std::abs(pos_error) < 0.01) {
                    direction = "保持";
                } else if (pos_error > 0) {
                    direction = "↑向上";
                } else {
                    direction = "↓向下";
                }
                
                // HipY和Knee主要控制垂直方向
                if (j == 1 || j == 2) {  // HipY或Knee
                    leg_vertical_error += pos_error;
                }
                
                std::cout << "    " << joint_names_short[j] << ": 误差=" 
                          << std::setprecision(3) << pos_error << " rad → " << direction << "\n";
            }
            
            // 腿的整体垂直方向
            std::string leg_direction = "";
            if (std::abs(leg_vertical_error) < 0.02) {
                leg_direction = "保持高度";
            } else if (leg_vertical_error > 0) {
                leg_direction = "↑向上抬起";
            } else {
                leg_direction = "↓向下压低";
            }
            std::cout << "    整体垂直方向: " << leg_direction 
                      << " (HipY+Knee误差=" << std::setprecision(3) << leg_vertical_error << " rad)\n";
            std::cout << "\n";
        }
        
        // 4. 关节运动趋势总结
        std::cout << "[关节运动趋势总结]\n";
        int moving_up = 0, moving_down = 0, keeping = 0;
        for (int i = 0; i < 12; i++) {
            float goal_pos_flipped = ra.goal_joint_pos(i) * sign_flip_map[i];
            float pos_error = goal_pos_flipped - obs_snap.joint_pos(i);
            if (std::abs(pos_error) < 0.01) keeping++;
            else if (pos_error > 0) moving_up++;
            else moving_down++;
        }
        std::cout << "  ↑ 向上运动: " << moving_up << " 个关节\n";
        std::cout << "  ↓ 向下运动: " << moving_down << " 个关节\n";
        std::cout << "  ➡ 保持位置: " << keeping << " 个关节\n";
        
        std::cout << "====================================\n\n";
    }
    
    void PolicyRunner(){
        int run_cnt_record = -1;
        while (start_flag_){
            
            if(state_run_cnt_%policy_ptr_->decimation_ == 0 && state_run_cnt_ != run_cnt_record){
                timespec start_timestamp, end_timestamp;
                clock_gettime(CLOCK_MONOTONIC,&start_timestamp);
                RobotBasicState rbs_snap;
                {
                    std::lock_guard<std::mutex> lock(rbs_mutex_);
                    rbs_snap = rbs_;
                }
                auto ra = policy_ptr_->GetRobotAction(rbs_snap);

                for(int i=0;i<6;++i){// 前腿和后腿的Kp分别乘以不同的缩放系数
                    ra.kp(i) *= robot_data_all->front_leg_kp_scale;
                    ra.kd(i) *= robot_data_all->front_leg_kd_scale;
                }
                for(int i=6;i<12;++i){// 前腿和后腿的Kp分别乘以不同的缩放系数
                    ra.kp(i) *= robot_data_all->back_leg_kp_scale;
                    ra.kd(i) *= robot_data_all->back_leg_kd_scale;
                }
               
                MatXf res = ra.ConvertToMat();
                

                // 与 SetJointCommand(res) 一致写入 SHM，避免 RoboPro/录包与真机 PD 输入不一致
                copy_joint_command_mat_to_shared_memory(res, 12);
                
                ri_ptr_->SetJointCommand(res);

                // RL_DEBUG_CHAIN=1：核对 SetJointCommand 的矩阵与接口缓存一致（应 max|Δ|≈0）
                {
                    const char* chain = std::getenv("RL_DEBUG_CHAIN");
                    if (chain && chain[0] == '1' && chain[1] == '\0') {
                        static int chain_cnt = 0;
                        if ((chain_cnt++ % 25) == 0) {
                            MatXf jc = ri_ptr_->GetJointCommand();
                            float max_diff = 0.f;
                            const int nrow = std::min(12, std::min(static_cast<int>(res.rows()),
                                                                  static_cast<int>(jc.rows())));
                            for (int i = 0; i < nrow; ++i) {
                                for (int c = 0; c < 5; ++c) {
                                    max_diff = std::max(max_diff, std::abs(res(i, c) - jc(i, c)));
                                }
                            }
                            std::cout << "[RL链路对齐] res 与 ri_ptr_->GetJointCommand() max|Δ|=" << max_diff
                                      << " (未钳位前矩阵，应≈0)\n";
                        }
                    }
                }
                
                // 调试输出
                PrintPolicyDebugInfo(ra, rbs_snap);
                
                run_cnt_record = state_run_cnt_;
                clock_gettime(CLOCK_MONOTONIC,&end_timestamp);
                policy_cost_time_ = (end_timestamp.tv_sec-start_timestamp.tv_sec)*1e3 
                                    +(end_timestamp.tv_nsec-start_timestamp.tv_nsec)/1e6;
                // std::cout << "cost_time:  " << policy_cost_time_ << " ms\n";
            }
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    }

public:
    RLControlStateONNX(const RobotType& robot_type, const std::string& state_name, 
        std::shared_ptr<ControllerData> data_ptr):StateBase(robot_type, state_name, data_ptr){
        std::memset(&rbs_, 0, sizeof(rbs_));
        
        // 检查环境变量是否启用调试输出
        // 注意：使用sudo时需要用 sudo -E 来保留环境变量，或者直接设置 enable_debug_output_ = true 来强制启用
        const char* debug_env = std::getenv("RL_DEBUG_OUTPUT");
        if (debug_env) {
            std::cout << "[RL调试] 检测到环境变量 RL_DEBUG_OUTPUT=" << debug_env << std::endl;
        } else {
            std::cout << "[RL调试] 未检测到环境变量 RL_DEBUG_OUTPUT（使用 sudo -E 来保留环境变量）" << std::endl;
        }
        
        if (debug_env && (std::string(debug_env) == "1" || std::string(debug_env) == "true")) {
            enable_debug_output_ = true;
            std::cout << "[RL调试] ✓ 已启用策略调试输出（通过环境变量 RL_DEBUG_OUTPUT=1）\n";
        } else {
            enable_debug_output_ = false;
            std::cout << "[RL调试] ✗ 策略调试输出已禁用（设置 RL_DEBUG_OUTPUT=1 并使用 sudo -E 来启用）\n";
        }
        debug_print_counter_ = 0;
        
        test_policy_ = std::make_shared<MydogTestPolicyRunnerONNX>("test_onnx");
        policy_ptr_ = test_policy_;
        if(!policy_ptr_){
            std::cerr << "[ERROR] Failed to initialize ONNX policy runner." << std::endl;
            exit(0);
        }  
        policy_ptr_->DisplayPolicyInfo();
        data_ptr_->policy_warmup_ptr = policy_ptr_;
        }
    ~RLControlStateONNX(){}

    virtual void OnEnter() {
        log_(INFO,"RLControlStateONNX entered" );
        state_run_cnt_ = -1;
        start_flag_ = true;
        VecXf current_joint_pos = ri_ptr_->GetJointPosition();
        
        // 调试输出：显示进入RL控制时的关节状态
        std::cout << "\n========== [RL控制进入] 初始关节位置 ==========\n";
        std::cout << "实际位置:\n";
        std::cout << "FL: HipX=" << current_joint_pos(0) << ", HipY=" << current_joint_pos(1) << ", Knee=" << current_joint_pos(2) << "\n";
        std::cout << "FR: HipX=" << current_joint_pos(3) << ", HipY=" << current_joint_pos(4) << ", Knee=" << current_joint_pos(5) << "\n";
        std::cout << "HL: HipX=" << current_joint_pos(6) << ", HipY=" << current_joint_pos(7) << ", Knee=" << current_joint_pos(8) << "\n";
        std::cout << "HR: HipX=" << current_joint_pos(9) << ", HipY=" << current_joint_pos(10) << ", Knee=" << current_joint_pos(11) << "\n";
        std::cout << "==========================================\n\n";
        smoothed_cmd_vel_.setZero();
        cmd_vel_initialized_ = false;

        policy_ptr_->OnEnter();

        run_policy_thread_ = std::thread(std::bind(&RLControlStateONNX::PolicyRunner, this));
        StateBase::msfb_.UpdateCurrentState(RobotMotionState::RLControlMode);
        uc_ptr_->SetMotionStateFeedback(StateBase::msfb_);
    };

    virtual void OnExit() { 
        start_flag_ = false;
        run_policy_thread_.join();
        state_run_cnt_ = -1;
    }

    virtual void Run() {
        UpdateRobotObservation();
        ds_ptr_->InsertScopeData(0, policy_cost_time_);
        state_run_cnt_++;
    }

    virtual bool LoseControlJudge() {
        if(uc_ptr_->GetUserCommand().target_mode == int(RobotMotionState::JointDamping)) return true;
        return false;
    }

    bool PostureUnsafeCheck(){
        // Vec3f rpy = ri_ptr_->GetImuRpy();
        // if(fabs(rpy(0)) > 30./180*M_PI || fabs(rpy(1)) > 45./180*M_PI){
        //     std::cout << "posture value: " << 180./M_PI*rpy.transpose() << std::endl;
        //     return true;
        // }
        return false;
    }

    virtual StateName GetNextStateName() {
        

        // 支持直接从idle进入RL控制模式（跳过站立模式）
        if(uc_ptr_->GetUserCommand().target_mode == int(RobotMotionState::JointDamping)) {
            return StateName::kJointDamping;
        }
        return StateName::kRLControl;
    }
};

// 静态成员初始化
bool RLControlStateONNX::enable_debug_output_ = false;
int RLControlStateONNX::debug_print_counter_ = 0;


#endif  // RL_CONTROL_STATE_ONNX_HPP_
