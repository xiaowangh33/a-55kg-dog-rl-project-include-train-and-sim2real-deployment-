
/**
 * @file standup_state.hpp
 * @brief from sit state to stand state (Modified for smoother rising)
 * @author mazunwang (Modified by Assistant)
 * @version 1.1
 * @date 2024-05-29
 * * @copyright Copyright (c) 2024  DeepRobotics
 * */
 #ifndef STANDUP_STATE_HPP_
 #define STANDUP_STATE_HPP_
 
 #include "state_base.h"
 #include <iostream>
 #include <iomanip>
 #include <cmath>
 #include <algorithm>
 #include "quardLeg_defines.h"
 
 class StandUpState : public StateBase{
 private:
 
     VecXf init_joint_pos_, init_joint_vel_, current_joint_pos_, current_joint_vel_;
     float time_stamp_record_, run_time_;
     VecXf goal_joint_pos_, kp_, kd_;
     
     // 外展角（站稳用）
     float hipx_front =  0.0;  // 减小外展角，避免外展太多
     float hipx_back  =  0.0;  // 减小外展角，避免外展太多
 
    // 站立高度相关 (重置姿态的角度)
    float hipy = -1.4;
    float hipy_front_left = -1.46;   // 左前腿(FL)第一阶段HipY角度（约103度，让前腿大腿多转一点，重心后移）
    float hipy_front_right = -1.46;  // 右前腿(FR)第一阶段HipY角度（约103度，让前腿大腿多转一点，重心后移）
    float knee_front =  1.34;  // 前腿第一阶段小腿目标角度（1.6弧度，约91.7度）
    float knee_back =  1.34;   // 后腿第一阶段小腿目标角度（1.4弧度，约80.2度）
 
     MatXf joint_cmd_;
     
     // ================= 修改区域 Start =================
     // 将原本单一的时间拆分为两个
     float reset_duration_ = 10.0; // 第一阶段：调整姿态趴在地上的时间（增加时间让动作更慢）
     float rise_duration_  = 10.0; // 第二阶段：缓慢站起来的时间（调大这个数值可以让它起得更慢）
     // ================= 修改区域 End ===================


     RobotBasicState rbs_;//

     // 站立过程跟踪日志：到位阈值与打印间隔（可按需改）
     static constexpr float kStandupReachPosTolRad_ = 0.04f;   // ~2.3°
     static constexpr float kStandupReachVelTolRadS_ = 0.12f;
     static constexpr float kStandupTauMismatchNm_ = 4.0f;     // PD期望与实测力矩差异告警
     float standup_track_log_interval_ = 1.0f;                 // 秒
     float standup_last_log_t_ = -1e9f;                        // 上次打印日志的 current_t

    /** 与策略 decimation_ 对齐的预热步计数（站立保持阶段后台推理，不下发 RL 力矩） */
    int standup_rl_warmup_stride_counter_ = 0;

    /** 平面 2R 重力前馈（test2 指南 τ=G(q)；主要抵消大腿/小腿连杆自重，不含躯干经足端分配的静载） */
    struct LegGravParam {
        float l1{0.f};
        float l2{0.f};
        float lc1{0.f};
        float lc2{0.f};
        float m1{0.f};
        float m2{0.f};
        float g{9.81f};
    };
    LegGravParam leg_grav_param_;
    /** 实机若 FR/HR 的 HipY/Knee 前馈方向与 FL/HL 相反，改为 true */
    static constexpr bool kGravFfFlipMirroredLegsHipYKnee = false;

    void LogStandupTracking(float current_t,
                             const VecXf& planning_joint_pos,
                             const VecXf& planning_joint_vel,
                             const VecXf& kp_scaled,
                             const VecXf& kd_scaled,
                             const VecXf& joint_pos,
                             const VecXf& joint_vel,
                             const VecXf& joint_tau) {
         if (current_t - standup_last_log_t_ < standup_track_log_interval_) {
             return;
         }
         standup_last_log_t_ = current_t;

         static const char* kJointNames[12] = {
             "FL_HipX", "FL_HipY", "FL_Knee",
             "FR_HipX", "FR_HipY", "FR_Knee",
             "HL_HipX", "HL_HipY", "HL_Knee",
             "HR_HipX", "HR_HipY", "HR_Knee"
         };

         const int n = std::min((int)joint_pos.size(), 12);
         std::cout << "\n========== [站立跟踪日志] t=" << std::fixed << std::setprecision(2) << current_t
                   << "s ";
         if (current_t <= reset_duration_) {
             std::cout << "阶段=姿态调整(0~" << std::setprecision(1) << reset_duration_ << "s 内插值)\n";
         } else {
             std::cout << "阶段=保持目标姿态(等待切换RL)\n";
         }

         for (int i = 0; i < n; ++i) {
             const float pos_err = planning_joint_pos(i) - joint_pos(i);
             const float vel_err = planning_joint_vel(i) - joint_vel(i);
             const float tau_pd = kp_scaled(i) * pos_err + kd_scaled(i) * vel_err;
             const float tau_fb = joint_tau(i);
             const float tau_diff = std::fabs(tau_pd - tau_fb);

             const bool pos_ok = std::fabs(pos_err) < kStandupReachPosTolRad_;
             const bool vel_ok = std::fabs(joint_vel(i)) < kStandupReachVelTolRadS_;
             const bool reached = pos_ok && vel_ok;
             const bool tau_mismatch = tau_diff > kStandupTauMismatchNm_;

             std::cout << "  [" << i << "] " << kJointNames[i]
                       << std::setprecision(4)
                       << " 规划pos=" << planning_joint_pos(i) << " 实际pos=" << joint_pos(i)
                       << " Δpos(rad)=" << pos_err
                       << " 规划vel=" << planning_joint_vel(i) << " 实际vel=" << joint_vel(i)
                       << " PDτ(Nm)=" << tau_pd << " 实测τ(Nm)=" << tau_fb
                       << " |Δτ|=" << tau_diff;

             if (reached && !tau_mismatch) {
                 std::cout << " → 跟踪到位\n";
             } else {
                 std::cout << " → 未完全到位: ";
                 if (current_t <= reset_duration_) {
                     std::cout << "轨迹尚在第一阶段内插值(未要求已到最终goal); ";
                 }
                 if (!pos_ok) {
                     std::cout << "位置误差|Δpos|=" << std::fabs(pos_err) << "rad>tol "
                               << kStandupReachPosTolRad_ << "; ";
                 }
                 if (!vel_ok) {
                     std::cout << "|实际速度|=" << std::fabs(joint_vel(i))
                               << "rad/s>tol " << kStandupReachVelTolRadS_ << "; ";
                 }
                 if (tau_mismatch) {
                     std::cout << "PD期望力矩与实测力矩差|Δτ|=" << tau_diff
                               << "Nm(可能:驱动器力矩限幅/摩擦/编码器标定/安全限位削扭); ";
                 }
                 std::cout << "\n";
             }
         }
         std::cout << "==========================================\n" << std::endl;
     }
 
     void GetRobotJointValue(){
         current_joint_pos_ = ri_ptr_->GetJointPosition();
         current_joint_vel_ = ri_ptr_->GetJointVelocity();
         run_time_ = ri_ptr_->GetInterfaceTimeStamp();
     }
 
     void RecordJointData(){
         init_joint_pos_ = current_joint_pos_;
         init_joint_vel_ = current_joint_vel_;
         time_stamp_record_ = run_time_;
     }
 
     float GetCubicSplinePos(float x0, float v0, float xf, float vf, float t, float T){
         if(t >= T) return xf;
         float a, b, c, d;
         d = x0;
         c = v0;
         a = (vf*T - 2*xf + v0*T + 2*x0) / pow(T, 3);
         b = (3*xf - vf*T - 2*v0*T - 3*x0) / pow(T, 2);
         return a*pow(t, 3)+b*pow(t, 2)+c*t+d;
     }
     float GetCubicSplineVel(float x0, float v0, float xf, float vf, float t, float T){
         if(t >= T) return 0;
         float a, b, c;
         c = v0;
         a = (vf*T - 2*xf + v0*T + 2*x0) / pow(T, 3);
         b = (3*xf - vf*T - 2*v0*T - 3*x0) / pow(T, 2);
         return 3.*a*pow(t, 2) + 2.*b*t + c;
     }
 
     float GetHipYPosByHeight(float h){
         float l1 = cp_ptr_->thigh_len_;
         float l2 = cp_ptr_->shank_len_;
         // float default_pos = (cp_ptr_->fl_joint_lower_(1)+cp_ptr_->fl_joint_upper_(1)) / 2.;
         if(fabs(h) >= l1 + l2) {
             std::cerr << "error height input" << std::endl;
             return 0;
         }
         float theta = -acos((l1*l1+h*h-l2*l2)/(2.*h*l1));
         theta = LimitNumber(theta, cp_ptr_->fl_joint_lower_(1), cp_ptr_->fl_joint_upper_(1));
         return theta;
     }
 
     float GetKneePosByHeight(float h){
         float l1 = cp_ptr_->thigh_len_;
         float l2 = cp_ptr_->shank_len_;
         // float default_pos = (cp_ptr_->fl_joint_lower_(2)+cp_ptr_->fl_joint_upper_(2)) / 2.;
         if(fabs(h) >= l1 + l2) {
             std::cerr << "error height input" << std::endl;
             return 0;
         }
         float theta = M_PI-acos((l1*l1+l2*l2-h*h)/(2*l1*l2));
        theta = LimitNumber(theta, cp_ptr_->fl_joint_lower_(2), cp_ptr_->fl_joint_upper_(2));
        return theta;
    }

    void InitLegGravParamFromCp() {
        leg_grav_param_.l1 = cp_ptr_->thigh_len_;
        leg_grav_param_.l2 = cp_ptr_->shank_len_;
        leg_grav_param_.lc1 = 0.5f * leg_grav_param_.l1;
        leg_grav_param_.lc2 = 0.5f * leg_grav_param_.l2;
        // URDF dog_4.3 量级：thigh ~3.847 kg；m2 = shank 0.516 + foot 0.127（可实机标定）
        leg_grav_param_.m1 = 3.847f;
        leg_grav_param_.m2 = 0.643f;
        leg_grav_param_.g = 9.81f;
    }

    void ClampFeedforwardTorque(VecXf& tau) const {
        const int n = std::min((int)tau.size(), 12);
        for (int i = 0; i < n; ++i) {
            const int j = i % 3;
            const float lim = cp_ptr_->torque_limit_(j);
            tau(i) = LimitNumber(tau(i), -lim, lim);
        }
    }

    /** @brief 由测量关节角实时计算 12 轴重力前馈（HipX=0） */
    VecXf ComputeGravityFeedforward12(const VecXf& q) const {
        VecXf tau = VecXf::Zero(12);
        if (q.size() < 12) {
            return tau;
        }
        const float g = leg_grav_param_.g;
        const float l1 = leg_grav_param_.l1;
        const float lc1 = leg_grav_param_.lc1;
        const float lc2 = leg_grav_param_.lc2;
        const float m1 = leg_grav_param_.m1;
        const float m2 = leg_grav_param_.m2;
        const float c1 = (m1 * lc1 + m2 * l1) * g;
        const float c2 = m2 * lc2 * g;

        for (int leg = 0; leg < 4; ++leg) {
            const int b = leg * 3;
            const float q1 = q(b + 1);
            const float q2 = q(b + 2);
            const float tau_knee = c2 * std::cos(q1 + q2);
            const float tau_hipy = c1 * std::cos(q1) + tau_knee;
            float hy = tau_hipy;
            float kn = tau_knee;
            if (kGravFfFlipMirroredLegsHipYKnee && (leg == 1 || leg == 3)) {
                hy = -hy;
                kn = -kn;
            }
            tau(b + 1) = hy;
            tau(b + 2) = kn;
        }
        ClampFeedforwardTorque(tau);
        return tau;
    }
 
 public:
     StandUpState(const RobotType& robot_type, const std::string& state_name, 
         std::shared_ptr<ControllerData> data_ptr):StateBase(robot_type, state_name, data_ptr){
             //goal_joint_pos_ = Vec3f(0., GetHipYPosByHeight(cp_ptr_->pre_height_), GetKneePosByHeight(cp_ptr_->pre_height_)).replicate(4, 1);
            goal_joint_pos_ = VecXf(12);
            goal_joint_pos_ <<
    // FL
                hipx_front, hipy_front_left, knee_front,  // 左前腿使用独立的HipY角度，前腿小腿1.6
    // FR
                -hipx_front, hipy_front_right, knee_front,  // 右前腿使用独立的HipY角度，前腿小腿1.6
    // HL
                hipx_back,  hipy, knee_back,         // 后腿使用标准HipY角度，后腿小腿1.4
    // HR
                -hipx_back, hipy, knee_back;         // 后腿使用标准HipY角度，后腿小腿1.4

            data_ptr_->standup_goal_joint_pos = goal_joint_pos_;

             kp_ = VecXf(12);
             kd_ = VecXf(12);     
             kp_ = cp_ptr_->swing_leg_kp_.replicate(4, 1);
             kd_ = cp_ptr_->swing_leg_kd_.replicate(4, 1);
             joint_cmd_ = MatXf::Zero(12, 5);
             joint_cmd_.col(0) = kp_;
             joint_cmd_.col(2) = kd_;


             
             // 如果你想从外部config读取reset时间，可以保留下面这行，否则使用类成员变量定义的默认值
             //reset_duration_ = cp_ptr_->stand_duration_; 
             reset_duration_ = 14.0;  // 第一阶段：调整姿态时间（增加时间让动作更慢）
             // 第二阶段：缓慢站起来的时间（调大这个数值可以让它起得更慢）
             // 注意：这里会覆盖类成员变量的默认值，确保与类成员变量默认值保持一致
             rise_duration_ = 14.0;  // 第二阶段：站起时间（增加时间让动作更慢）
             InitLegGravParamFromCp();
        }
     ~StandUpState(){}


 
 
     virtual void OnEnter() {
        log_(INFO,"StandUpState entered" );

         GetRobotJointValue();
         RecordJointData();
         standup_last_log_t_ = -1e9f;
         standup_rl_warmup_stride_counter_ = 0;

         StateBase::msfb_.UpdateCurrentState(RobotMotionState::StandingUp);
         uc_ptr_->SetMotionStateFeedback(StateBase::msfb_);
     };
     virtual void OnExit() {
     }
    virtual void Run() {

        run_time_ = ri_ptr_->GetInterfaceTimeStamp();

        rbs_.base_rpy     = ri_ptr_->GetImuRpy();
        rbs_.base_rot_mat = RpyToRm(rbs_.base_rpy);
        rbs_.projected_gravity = RmToProjectedGravity(rbs_.base_rot_mat);
        rbs_.base_omega   = ri_ptr_->GetImuOmega();
        rbs_.base_acc     = ri_ptr_->GetImuAcc();
        rbs_.joint_pos    = ri_ptr_->GetJointPosition();
        rbs_.joint_vel    = ri_ptr_->GetJointVelocity();
        rbs_.joint_tau    = ri_ptr_->GetJointTorque();

        current_joint_pos_ = rbs_.joint_pos;
        current_joint_vel_ = rbs_.joint_vel;

        copy_robo_state_to_shared_memory(rbs_, 12);

        // RL 策略预热：在站立保持阶段用真实观测喂策略，预热 last_action
        if (data_ptr_->policy_warmup_ptr) {
            standup_rl_warmup_stride_counter_++;
            if (standup_rl_warmup_stride_counter_ % data_ptr_->policy_warmup_ptr->decimation_ == 0) {
                data_ptr_->policy_warmup_ptr->WarmupObservationOnly(rbs_);
            }
        }

        // 安全检测：如果检测到关节位置与初始位置偏差过大（可能是手动改变了角度）
        // 重新记录初始位置，避免产生过大的恢复力矩
        float max_position_error = 0.0f;
        for(int i = 0; i < current_joint_pos_.rows(); ++i) {
            float error = fabs(current_joint_pos_(i) - init_joint_pos_(i));
            if(error > max_position_error) {
                max_position_error = error;
            }
        }
        
        // 如果偏差超过阈值（例如0.5弧度，约28.6度），重新初始化轨迹
        // const float POSITION_ERROR_THRESHOLD = 0.5f;  // 弧度
        // if(max_position_error > POSITION_ERROR_THRESHOLD) {
        //     std::cout << "[站立程序] 警告：检测到关节位置偏差过大 (" << max_position_error 
        //               << " 弧度)，重新初始化轨迹以避免危险运动" << std::endl;
        //     RecordJointData();  // 重新记录当前位置作为新的初始位置
        // }
        
        VecXf planning_joint_pos(current_joint_pos_.rows());
        VecXf planning_joint_vel(current_joint_pos_.rows());
        
        float current_t = run_time_ - time_stamp_record_;
         
         // 调试输出：每1秒打印一次进度
         static float last_print_time = -1.0;
         if(current_t - last_print_time >= 1.0) {
             if(current_t <= reset_duration_) {
                 std::cout << "[站立程序] 调整姿态中... (" << std::fixed << std::setprecision(1) 
                           << current_t << "/" << reset_duration_ << " 秒)" << std::endl;
             } else {
                 std::cout << "[站立程序] 姿态调整完成，保持当前姿态，等待切换到RL控制模式（按'c'键）" << std::endl;
             }
             last_print_time = current_t;
         }
 
         // 阶段一：重置姿态 (趴下/收腿)
         // 使用 reset_duration_，支持前后腿和大小腿的不同开始时间
         if(current_t <= reset_duration_){
             // 前后腿和大小腿的延迟控制
             float front_leg_delay = 0.0f;  // 前腿立即开始
             float back_leg_delay_ratio = 0.0f;  // 后腿延迟14%的时间才开始
             float back_leg_start_time = reset_duration_ * back_leg_delay_ratio;
             
             // 大小腿的延迟控制
             float front_knee_delay_ratio = 0.0f;  // 前腿小腿（Knee）延迟16%的时间才开始
             float front_knee_start_time = reset_duration_ * front_knee_delay_ratio;
             
             // 后腿小腿相对于后腿大腿的额外延迟
             float back_knee_delay_after_back_leg_ratio = 0.0f;  // 后腿小腿在后腿开始后，再延迟10%的时间才开始
             float back_knee_start_time = back_leg_start_time + reset_duration_ * back_knee_delay_after_back_leg_ratio;
             
             // 计算各关节的有效时间（考虑延迟）
             for(int i=0;i<current_joint_pos_.rows();++i){
                 int leg_idx = i / 3;  // 0=FL, 1=FR, 2=HL, 3=HR
                 int joint_idx = i % 3; // 0=HipX, 1=HipY, 2=Knee
                 
                 float effective_time = current_t;
                 float effective_duration = reset_duration_;
                 
                 // 前后腿延迟控制
                 bool is_front_leg = (leg_idx == 0 || leg_idx == 1);
                 if(!is_front_leg && current_t < back_leg_start_time) {
                     // 后腿还没开始，保持初始位置
                     planning_joint_pos(i) = init_joint_pos_(i);
                     planning_joint_vel(i) = 0.0f;
                     continue;
                 } else if(!is_front_leg) {
                     // 后腿延迟开始，调整有效时间和持续时间
                     effective_time = current_t - back_leg_start_time;
                     effective_duration = reset_duration_ - back_leg_start_time;
                 }
                 
                 // HipX关节：也进行轨迹规划，使用goal_joint_pos_中设置的目标值
                 // 注意：如果想让HipX保持初始位置，可以取消注释下面的代码
                 // if(joint_idx == 0) {  // HipX关节
                 //     planning_joint_pos(i) = init_joint_pos_(i);
                 //     planning_joint_vel(i) = 0.0f;
                 //     continue;
                 // }
                 
                 // 大小腿延迟控制（只对Knee关节）
                 if(joint_idx == 2) {  // Knee关节
                     if(is_front_leg) {
                         // 前腿小腿：使用前腿小腿延迟
                         if(current_t < front_knee_start_time) {
                             // 前腿小腿还没开始，保持初始位置
                             planning_joint_pos(i) = init_joint_pos_(i);
                             planning_joint_vel(i) = 0.0f;
                             continue;
                         } else {
                             // 前腿小腿延迟开始，调整有效时间
                             float knee_effective_time = current_t - front_knee_start_time;
                             float knee_effective_duration = reset_duration_ - front_knee_start_time;
                             planning_joint_pos(i) = GetCubicSplinePos(init_joint_pos_(i), init_joint_vel_(i), goal_joint_pos_(i), 0, 
                                                                         knee_effective_time, knee_effective_duration);
                             planning_joint_vel(i) = GetCubicSplineVel(init_joint_pos_(i), init_joint_vel_(i), goal_joint_pos_(i), 0, 
                                                                         knee_effective_time, knee_effective_duration);
                             continue;
                         }
                     } else {
                         // 后腿小腿：在后腿开始后，再额外延迟
                         if(current_t < back_knee_start_time) {
                             // 后腿小腿还没开始，保持初始位置
                             planning_joint_pos(i) = init_joint_pos_(i);
                             planning_joint_vel(i) = 0.0f;
                             continue;
                         } else {
                             // 后腿小腿延迟开始，调整有效时间
                             float knee_effective_time = current_t - back_knee_start_time;
                             float knee_effective_duration = reset_duration_ - back_knee_start_time;
                             planning_joint_pos(i) = GetCubicSplinePos(init_joint_pos_(i), init_joint_vel_(i), goal_joint_pos_(i), 0, 
                                                                         knee_effective_time, knee_effective_duration);
                             planning_joint_vel(i) = GetCubicSplineVel(init_joint_pos_(i), init_joint_vel_(i), goal_joint_pos_(i), 0, 
                                                                         knee_effective_time, knee_effective_duration);
                             continue;
                         }
                     }
                 }
                 
                 // HipY关节正常计算
                 planning_joint_pos(i) = GetCubicSplinePos(init_joint_pos_(i), init_joint_vel_(i), goal_joint_pos_(i), 0, 
                                                             effective_time, effective_duration);
                 planning_joint_vel(i) = GetCubicSplineVel(init_joint_pos_(i), init_joint_vel_(i), goal_joint_pos_(i), 0, 
                                                             effective_time, effective_duration);
             }
         }
         // 第一阶段结束后，持续保持第一阶段末的姿态
         else{
             // 保持goal_joint_pos_的姿态，速度为0（包括HipX关节）
             for(int i=0;i<current_joint_pos_.rows();++i){
                 // 所有关节（包括HipX）都保持goal_joint_pos_的姿态
                 planning_joint_pos(i) = goal_joint_pos_(i);
                 planning_joint_vel(i) = 0.0f;
             }
         }


         VecXf kp_scaled = kp_;
         // 前腿（FL/FR）：关节0,1,2 和 3,4,5
         int motor_idx_in_leg=0;
         for(int i = 0; i < 6; i++) {
            kp_scaled(i) = robot_data_all->kp_base[motor_idx_in_leg]*robot_data_all->front_leg_kp_scale;
            motor_idx_in_leg = (motor_idx_in_leg + 1) % 3;  // 0,1,2循环
            }
         // 后腿（HL/HR）：关节6,7,8 和 9,10,11
         motor_idx_in_leg=0;
         for(int i = 6; i < 12; i++) {
            kp_scaled(i) = robot_data_all->kp_base[motor_idx_in_leg]*robot_data_all->back_leg_kp_scale;
            motor_idx_in_leg = (motor_idx_in_leg + 1) % 3;  // 0,1,2循环
         }
        VecXf kd_scaled = kd_;
        // 前腿（FL/FR）：关节0,1,2 和 3,4,5
        motor_idx_in_leg=0;
        for(int i = 0; i < 6; i++) {
            kd_scaled(i) = robot_data_all->kd_base[motor_idx_in_leg]*robot_data_all->front_leg_kd_scale;
            motor_idx_in_leg = (motor_idx_in_leg + 1) % 3;  // 0,1,2循环
        }
        // 后腿（HL/HR）：关节6,7,8 和 9,10,11
        motor_idx_in_leg=0;
        for(int i = 6; i < 12; i++) {   
            kd_scaled(i) = robot_data_all->kd_base[motor_idx_in_leg]*robot_data_all->back_leg_kd_scale;
            motor_idx_in_leg = (motor_idx_in_leg + 1) % 3;  // 0,1,2循环
        }

         
         joint_cmd_.col(0) = kp_scaled;
         joint_cmd_.col(1) = planning_joint_pos;
         joint_cmd_.col(2)= kd_scaled;
         joint_cmd_.col(3) = planning_joint_vel;
         const VecXf tau_ff = ComputeGravityFeedforward12(current_joint_pos_);
         joint_cmd_.col(4) = tau_ff;

         for(int i=0;i<DOF_COUNT;i++)
         {
            robot_data_all->joint_cmd[i].kp = kp_scaled(i);
            robot_data_all->joint_cmd[i].kd = kd_scaled(i);
            robot_data_all->joint_cmd[i].goal_joint_pos = planning_joint_pos(i);
            robot_data_all->joint_cmd[i].goal_joint_vel = planning_joint_vel(i);
            robot_data_all->joint_cmd[i].torque_feedforward = tau_ff(i);

         }

         LogStandupTracking(current_t, planning_joint_pos, planning_joint_vel,
                            kp_scaled, kd_scaled, current_joint_pos_, current_joint_vel_,
                            rbs_.joint_tau);

         ri_ptr_->SetJointCommand(joint_cmd_);




     }
 
     virtual bool LoseControlJudge() {
         if(uc_ptr_->GetUserCommand().target_mode == int(RobotMotionState::JointDamping)) return true;
         return false;
     }
 
     virtual StateName GetNextStateName() {
         // 第一阶段结束后，持续保持姿态，等待切换到RL控制模式
         if(run_time_ - time_stamp_record_ <= reset_duration_){
             return StateName::kStandUp;
         }else{
             if(uc_ptr_->GetUserCommand().target_mode == int(RobotMotionState::RLControlMode)){
                 return StateName::kRLControl;
             }
             if(uc_ptr_->GetUserCommand().target_mode == int(RobotMotionState::PACEChirpCollect)){
                 return StateName::kPACEChirpCollect;
             }
         }
         return StateName::kStandUp;
     }
 };
 
 #endif