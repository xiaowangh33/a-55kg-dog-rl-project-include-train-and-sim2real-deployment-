// /**
//  * @file Mydog_test_policy_runner_onnx.hpp
//  * @brief 
//  * @author Bo (Percy) Peng
//  * @version 1.1
//  * @date 2025-08-10
//  * 
//  * @copyright Copyright (c) 2025  DeepRobotics
//  */

//  #ifndef Mydog_TEST_POLICY_RUNNER_ONNX_HPP_
//  #define Mydog_TEST_POLICY_RUNNER_ONNX_HPP_
 
//  #include "policy_runner_base.hpp"
//  #include <onnxruntime_cxx_api.h>
//  #include <Eigen/Dense>
//  #include <string>
//  #include <vector>
//  #include <iostream>
//  #include <unordered_map>
//  #include <sys/mman.h>
//  #include <sys/stat.h>
//  #include <fcntl.h>
//  #include <unistd.h>
//  #include <cstring>  // memcpy
//  #include <thread>   //  新增
//  #include <atomic>   // 新增
//  #include <chrono>   // 新增
 
//  using namespace types;
 
//  class MydogTestPolicyRunnerONNX : public PolicyRunnerBase {
//  private:
//      std::string model_path_;
 
//      Ort::Env env_;
//      Ort::SessionOptions session_options_;
//      Ort::Session session_;
//      Ort::MemoryInfo memory_info_;
 
//      std::vector<const char*> input_names_;
//      std::vector<const char*> output_names_;
 
//      const int obs_dim_ = 45;
//      const int act_dim_ = 12;
//      const int motor_num = 12;
 
//      VecXf current_obs_;
//      VecXf joint_pos_rl = VecXf(act_dim_);// in rl sequence
//      VecXf joint_vel_rl = VecXf(act_dim_);
     
//      VecXf last_action, tmp_action, action;
//      VecXf projected_gravity;
 
//      VecXf dof_pos_default_robot, dof_pos_default_policy;
//      VecXf kp_, kd_;
//      Vec3f max_cmd_vel_, gravity_direction = Vec3f(0., 0., -1.);
 
//      std::vector<int> robot2policy_idx, policy2robot_idx;
 
//      float omega_scale_ = 0.25;
//      float dof_vel_scale_ = 0.05;
 
//      std::vector<std::string> robot_order = {
//          "FL_HipX_joint", "FL_HipY_joint", "FL_Knee_joint",
//          "FR_HipX_joint", "FR_HipY_joint", "FR_Knee_joint",
//          "HL_HipX_joint", "HL_HipY_joint", "HL_Knee_joint",
//          "HR_HipX_joint", "HR_HipY_joint", "HR_Knee_joint"};
 
//      std::vector<std::string> policy_order = {
//          "FL_HipX_joint", "FL_HipY_joint", "FL_Knee_joint",
//          "FR_HipX_joint", "FR_HipY_joint", "FR_Knee_joint",
//          "HL_HipX_joint", "HL_HipY_joint", "HL_Knee_joint",
//          "HR_HipX_joint", "HR_HipY_joint", "HR_Knee_joint"};
 
//      std::vector<float> action_scale_robot = {0.125, 0.25, 0.25,
//                                               0.125, 0.25, 0.25,
//                                               0.125, 0.25, 0.25,
//                                               0.125, 0.25, 0.25};
 
//      RobotAction ra;
 
//      // ================== 共享内存相关 ==================
//      int shm_fd_ = -1;
//      float* shm_ptr_ = nullptr;
//      const std::string shm_name_ = "ros_motor_shm";
//       // 新增：后台线程和控制变量
//      std::thread* timer_ = nullptr;
//      std::atomic<bool> running_{true};
 
//  public:
//      MydogTestPolicyRunnerONNX(std::string policy_name) : PolicyRunnerBase(policy_name),
//          env_(ORT_LOGGING_LEVEL_WARNING, "ONNXPolicy"),
//          session_options_(),
//          memory_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)),
//          session_(nullptr)
//          {
//          model_path_ = GetAbsPath() + "/../policy/ppo/policy.onnx";        
//          std::cout << "[ONNX INIT] Loading model: " << model_path_ << std::endl;
 
//          session_options_.SetIntraOpNumThreads(1);
//          session_options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
 
//          session_ = Ort::Session(env_, model_path_.c_str(), session_options_);
//          std::cout << "[ONNX INIT] Model loaded successfully.\n"; 
 
//          input_names_ = {"obs"};
//          output_names_ = {"actions"};
 
//          dof_pos_default_policy.setZero(12);
//          dof_pos_default_policy <<  0.0000, -0.8500, 1.2000,
//                                     0.0000, -0.8500, 1.2000,
//                                     0.0000, -0.8500, 1.2000,
//                                     0.0000, -0.8500, 1.2000;
 
//          dof_pos_default_robot.setZero(12);
//          dof_pos_default_robot <<  0.0000, -0.8500, 1.2000,
//                                    0.0000, -0.8500, 1.2000,
//                                    0.0000, -0.8500, 1.2000,
//                                    0.0000, -0.8500, 1.2000;
 
//          kp_ = 30.*VecXf::Ones(12);
//          kd_ = 1. *VecXf::Ones(12);
//          max_cmd_vel_ << 0.8, 0.8, 0.8;
 
//          tmp_action = VecXf(act_dim_);
//          ra.goal_joint_pos = VecXf::Zero(act_dim_);
//          ra.goal_joint_vel = VecXf::Zero(act_dim_);
//          ra.tau_ff = VecXf::Zero(act_dim_);
//          ra.kp = kp_;
//          ra.kd = kd_;
         
//          robot2policy_idx = generate_permutation(robot_order, policy_order);
//          policy2robot_idx = generate_permutation(policy_order, robot_order);
 
//          // ================== 初始化共享内存 ==================
//          shm_fd_ = shm_open(shm_name_.c_str(), O_CREAT | O_RDWR, 0666);
//          if (shm_fd_ < 0) {
//              std::cerr << "[ERROR] Failed to open shared memory!" << std::endl;
//          } else {
//              if (ftruncate(shm_fd_, motor_num * sizeof(float)) != 0) {
//                  std::cerr << "[ERROR] Failed to set size of shared memory!" << std::endl;
//              }
//              shm_ptr_ = (float*)mmap(nullptr, motor_num * sizeof(float), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd_, 0);
//              if (shm_ptr_ == MAP_FAILED) {
//                  std::cerr << "[ERROR] mmap failed!" << std::endl;
//                  shm_ptr_ = nullptr;
//              } else {
//                  std::cout << "[SHM INIT] Shared memory initialized successfully." << std::endl;
//                  // 新增：初始化为0
//                  std::memset(shm_ptr_, 0, motor_num * sizeof(float));
//              }
//          }
 
//          decimation_ = 12;
//          // 修改点：启动后台线程实时写共享内存
//         timer_ = new std::thread([this](){
//             while(running_) {
//                 ComputeAndWriteTorque();
//                 std::this_thread::sleep_for(std::chrono::milliseconds(5)); // 200Hz
//             }
//         });
//      }
 
//      ~MydogTestPolicyRunnerONNX() {
//         //  修改点：停止后台线程
//         running_ = false;
//          if (shm_ptr_) {
//              munmap(shm_ptr_, motor_num * sizeof(float));
//          }
//          if (shm_fd_ >= 0) {
//              close(shm_fd_);
//              // shm_unlink(shm_name_.c_str()); // 可选
//          }
//      }
 
//      std::vector<int> generate_permutation(
//          const std::vector<std::string>& from, 
//          const std::vector<std::string>& to, 
//          int default_index = 0) 
//      {
//          std::unordered_map<std::string, int> idx_map;
//          for (int i = 0; i < from.size(); ++i) {
//              idx_map[from[i]] = i;
//          }
 
//          std::vector<int> perm;
//          for (const auto& name : to) {
//              auto it = idx_map.find(name);
//              if (it != idx_map.end()) {
//                  perm.push_back(it->second);
//              } else {
//                  perm.push_back(default_index);
//              }
//          }
//          return perm;
//      }
 
//      void DisplayPolicyInfo() override {
//          std::cout << "ONNX policy: " << policy_name_ << "\n";
//          std::cout << "path: " << model_path_ << "\n";
//          std::cout << "obs_dim: " << obs_dim_ << ", action_dim: " << act_dim_ << "\n";
//      }
 
//      void OnEnter() override {
//          run_cnt_ = 0;
//          current_obs_.setZero(obs_dim_);
//          std::cout << "[ONNX ENTER] PolicyRunner entered: " << policy_name_ << std::endl;
//      }
 
//      // ================== 新增：计算力矩并写共享内存 ==================
//      void ComputeAndWriteTorque() {
//          VecXf tau = kp_.cwiseProduct(ra.goal_joint_pos - joint_pos_rl) +
//                      kd_.cwiseProduct(ra.goal_joint_vel - VecXf::Zero(act_dim_)) +
//                      ra.tau_ff;
//          ra.tau_ff = tau;
 
//          if (shm_ptr_) {
//              std::memcpy(shm_ptr_, tau.data(), motor_num * sizeof(float));
//          }
//      }
 
//      RobotAction GetRobotAction(const RobotBasicState& ro) override {
//          Vec3f base_omgea = ro.base_omega * omega_scale_;
//          Vec3f projected_gravity = ro.base_rot_mat.inverse() * gravity_direction;
//          Vec3f cmd_vel = ro.cmd_vel_normlized.cwiseProduct(max_cmd_vel_);
 
//          for (int i = 0; i < act_dim_; ++i){
//              joint_pos_rl(i) = ro.joint_pos(robot2policy_idx[i]);
//              joint_vel_rl(i) = ro.joint_vel(robot2policy_idx[i]) * dof_vel_scale_;
//          }
//          joint_pos_rl -= dof_pos_default_policy;
 
//          current_obs_.setZero(obs_dim_);
//          current_obs_ << base_omgea,
//                          projected_gravity,
//                          cmd_vel,
//                          joint_pos_rl,
//                          joint_vel_rl,
//                          last_action;
 
//          std::array<int64_t, 2> input_shape{1, obs_dim_};
 
//          Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
//              memory_info_, 
//              current_obs_.data(), current_obs_.size(), 
//              input_shape.data(), input_shape.size());
         
//          std::vector<Ort::Value> inputs;
//          inputs.emplace_back(std::move(input_tensor));
 
//          auto output_tensors = session_.Run(Ort::RunOptions{nullptr},
//                                             input_names_.data(), 
//                                             inputs.data(), 1,
//                                             output_names_.data(), 1);
 
//          float* action_data = output_tensors[0].GetTensorMutableData<float>();
//          Eigen::Map<Eigen::MatrixXf> act(action_data, act_dim_, 1);
//          action = VecXf(act);
//          last_action = action;
         
//          for (int i = 0; i < act_dim_; ++i){
//              tmp_action(i) = action(policy2robot_idx[i]);
//              tmp_action(i) *= action_scale_robot[i];
//          }
//          tmp_action += dof_pos_default_robot;
 
//          ra.goal_joint_pos = tmp_action;
//          ra.goal_joint_vel = VecXf::Zero(act_dim_);
//          ra.tau_ff = VecXf::Zero(act_dim_);
//          ra.kp = kp_;
//          ra.kd = kd_;
//          ++run_cnt_;
 
//          // ================== 新增调用 ==================
//          ComputeAndWriteTorque();
 
//          return ra;
//      }
//  };
 
//  #endif  
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
//Mydog_TEST_POLICY_RUNNER_ONNX_HPP_
 
/**
 * @file Mydog_test_policy_runner_onnx.hpp
 * @brief 
 * @author Bo (Percy) Peng
 * @version 1.0
 * @date 2025-08-10
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */



#ifndef Mydog_TEST_POLICY_RUNNER_ONNX_HPP_
#define Mydog_TEST_POLICY_RUNNER_ONNX_HPP_


#include "policy_runner_base.hpp"
#include "../utils/coordinate_transform.hpp"
#include "../utils/rl_training_obs_alignment.hpp"
#include <onnxruntime_cxx_api.h>

#include <Eigen/Dense>
#include <string>
#include <vector>
#include <iostream>
#include <unordered_map>

using namespace types;

class MydogTestPolicyRunnerONNX : public PolicyRunnerBase {
private:
    std::string model_path_;

    Ort::Env env_;
    Ort::SessionOptions session_options_;
    Ort::Session session_;
    Ort::MemoryInfo memory_info_;

    
    std::vector<const char*> input_names_;
    std::vector<const char*> output_names_;

    static constexpr int obs_dim_ = rl_training_obs::kObsTotal;
    const int act_dim_ = 12;
    const int motor_num = 12;

    VecXf current_obs_;
    VecXf joint_pos_rl = VecXf(act_dim_);// in rl squenece
    VecXf joint_vel_rl = VecXf(act_dim_);
    
    VecXf last_action, tmp_action, action;
    VecXf projected_gravity;

    VecXf dof_pos_default_robot, dof_pos_default_policy;
    VecXf kp_, kd_;
    /** 固定前馈力矩 (N·m)，与 robot_order 索引一致；每周期写入 ra.tau_ff */
    VecXf tau_ff_fixed_;
    Vec3f max_cmd_vel_, gravity_direction = Vec3f(0., 0., -1.);

    

    std::vector<int> robot2policy_idx, policy2robot_idx;

    float omega_scale_ = rl_training_obs::kScaleBaseAngVel;
    float dof_vel_scale_ = rl_training_obs::kScaleJointVel;

    std::vector<std::string> robot_order = {
        "FL_HipX_joint", "FL_HipY_joint", "FL_Knee_joint",
        "FR_HipX_joint", "FR_HipY_joint", "FR_Knee_joint",
        "HL_HipX_joint", "HL_HipY_joint", "HL_Knee_joint",
        "HR_HipX_joint", "HR_HipY_joint", "HR_Knee_joint"};

    std::vector<std::string> policy_order = {
        "FL_HipX_joint", "FL_HipY_joint", "FL_Knee_joint",
        "FR_HipX_joint", "FR_HipY_joint", "FR_Knee_joint",
        "HL_HipX_joint", "HL_HipY_joint", "HL_Knee_joint",
        "HR_HipX_joint", "HR_HipY_joint", "HR_Knee_joint"};

    std::vector<float> action_scale_robot = {0.06, 0.12, 0.12,
                                             0.06, 0.12, 0.12,
                                             0.06, 0.12, 0.12,
                                             0.06, 0.12, 0.12};//记得对齐
    RobotAction ra;

public:
    MydogTestPolicyRunnerONNX(std::string policy_name) : PolicyRunnerBase(policy_name),
        env_(ORT_LOGGING_LEVEL_WARNING, "ONNXPolicy"),
        session_options_(),
        memory_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)),
        session_(nullptr)
        {
        
        
        // .onnx model需要单独生成
        model_path_ = GetAbsPath() + "/policy/ppo/policy.onnx";        
        
        // 调试信息
        std::cout << "[ONNX INIT] Loading model: " << model_path_ << std::endl;

        session_options_.SetIntraOpNumThreads(1);
        session_options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

        session_ = Ort::Session(env_, model_path_.c_str(), session_options_);
        std::cout << "[ONNX INIT] Model loaded successfully.\n"; 
        

        input_names_ = {"obs"};
        output_names_ = {"actions"};


        dof_pos_default_policy.setZero(12);
        
        dof_pos_default_policy <<  0.0000, -1.4600, 1.34,  
                                   0.0000, -1.4600, 1.34,  
                                   0.0000, -1.4600, 1.34,  
                                   0.0000, -1.4600, 1.34;  

        dof_pos_default_robot.setZero(12);
       
        dof_pos_default_robot <<  0.0000, -1.4600, 1.34,  
                                  0.0000, -1.4600, 1.34,  
                                  0.0000, -1.4600, 1.34,  
                                  0.0000, -1.4600, 1.34;  

        // 旧逻辑（保留）：高刚度易出现“前跳/侧翻时力矩过冲”
        // kp_ = 100.*VecXf::Ones(12);//40
        // kd_ = 1.0*VecXf::Ones(12);
        // 新逻辑：回到更稳的增益
        //kp_ = 280.*VecXf::Ones(12);
        kp_ = VecXf(12);
        // kp_ << 200, 280, 280,
        //        200, 280, 280,
        //        200, 280, 280,
        //        200, 280, 280;
        kp_ <<120,120,120,
              120,120,120,
              120,120,120,
              120,120,120;
        kd_ = 2.2*VecXf::Ones(12);
       
        // 新逻辑：中等幅值，兼顾可走性与稳定性
        max_cmd_vel_ << 1, 1.5, 1.5;

        std::cout << "[RL配置] HIPY_OFFSET_RAD=" << coordinate_transform::HipYOffsetRad()
                  << " KNEE_SUPPORT_OFFSET_RAD=" << coordinate_transform::KneeSupportOffsetRad()
                  << std::endl;

        tau_ff_fixed_.setZero(act_dim_);
        // 按 robot_order: FL(HipX,HipY,Knee), FR(...), HL(...), HR(...)
        tau_ff_fixed_ << 0, 0, 0,
                        0, 0, 0,  
                        0, 0, 0,
                        0, 0, 0;

        tmp_action = VecXf(act_dim_);
        last_action.setZero(act_dim_);
        ra.goal_joint_pos = VecXf::Zero(act_dim_);
        ra.goal_joint_vel = VecXf::Zero(act_dim_);
        ra.tau_ff = tau_ff_fixed_;
        ra.kp = kp_;
        ra.kd = kd_;
        
        robot2policy_idx = generate_permutation(robot_order, policy_order);
        policy2robot_idx = generate_permutation(policy_order, robot_order);
        for (int i = 0; i < act_dim_; ++i){
            std::cout << "robot2policy_idx[" << i << "]: " << robot2policy_idx[i] << std::endl;
            std::cout << "policy2robot_idx[" << i << "]: " << policy2robot_idx[i] << std::endl;
        }

        // Test the model
        for (int i = 0; i < 2; ++i) {
            VecXf dummy_input = VecXf::Ones(obs_dim_);
            std::array<int64_t, 2> input_shape{1, obs_dim_};

            Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
                memory_info_, dummy_input.data(), obs_dim_, input_shape.data(), input_shape.size());

            auto reaction = session_.Run(Ort::RunOptions{nullptr},
                                               input_names_.data(), &input_tensor, 1,
                                               output_names_.data(), 1);
            std::cout << policy_name_ << " ONNX policy network test success" << std::endl;
        }

        decimation_ = 20;//控制频率
    }

    ~MydogTestPolicyRunnerONNX() {}

    std::vector<int> generate_permutation(
        const std::vector<std::string>& from, 
        const std::vector<std::string>& to, 
        int default_index = 0) 
    {
        std::unordered_map<std::string, int> idx_map;
        for (int i = 0; i < from.size(); ++i) {
            idx_map[from[i]] = i;
        }

        std::vector<int> perm;
        for (const auto& name : to) {
            auto it = idx_map.find(name);
            if (it != idx_map.end()) {
                perm.push_back(it->second);
            } else {
                perm.push_back(default_index);  // 如果找不到，就填默认值
            }
        }

        return perm;
    }

    void DisplayPolicyInfo() override {
        std::cout << "ONNX policy: " << policy_name_ << "\n";
        std::cout << "path: " << model_path_ << "\n";
        std::cout << "obs_dim: " << obs_dim_ << ", action_dim: " << act_dim_ << "\n";
    }

    void OnEnter() override {
        log_(INFO,"MydogTestPolicyRunnerONNX entered" );
        run_cnt_ = 0;
        current_obs_.setZero(obs_dim_);
        // 不在此清零 last_action：站立阶段 WarmupObservationOnly 已用真实状态预热，避免切入 RL 首帧突变
        std::cout << "[ONNX ENTER] PolicyRunner entered: " << policy_name_ << std::endl;
    }

    void WarmupObservationOnly(const RobotBasicState& ro) override {
        RunPolicyInferenceUpdateLastAction(ro);
    }

    void RunPolicyInferenceUpdateLastAction(const RobotBasicState& ro) {
        Vec3f base_omgea = ro.base_omega * omega_scale_;
        Vec3f projected_gravity = ro.base_rot_mat.inverse() * gravity_direction;
        Vec3f cmd_vel = ro.cmd_vel_normlized.cwiseProduct(max_cmd_vel_);

        const float hipy_offset_to_policy = coordinate_transform::HipYOffsetRad();

        for (int i = 0; i < act_dim_; ++i){
            if(i==1 || i==4 || i==7 || i==10)
            {
                joint_pos_rl(robot2policy_idx[i]) = ro.joint_pos(i)-hipy_offset_to_policy;
            }
            else
            {
                joint_pos_rl(robot2policy_idx[i]) = ro.joint_pos(i);
            }
            
            joint_vel_rl(robot2policy_idx[i]) = ro.joint_vel(i) * dof_vel_scale_;
        }
        const float hipy_policy_raw_fl = joint_pos_rl(robot2policy_idx[1]);
        const float hipy_policy_raw_fr = joint_pos_rl(robot2policy_idx[4]);
        const float hipy_policy_raw_hl = joint_pos_rl(robot2policy_idx[7]);
        const float hipy_policy_raw_hr = joint_pos_rl(robot2policy_idx[10]);
        joint_pos_rl -= dof_pos_default_policy;
        if (run_cnt_ % 50 == 0) {
            std::cout << "[HipY链路] "
                      << "ro(" << ro.joint_pos(1) << ", " << ro.joint_pos(4) << ", "
                      << ro.joint_pos(7) << ", " << ro.joint_pos(10) << ") "
                      << "policy_raw(" << hipy_policy_raw_fl << ", " << hipy_policy_raw_fr << ", "
                      << hipy_policy_raw_hl << ", " << hipy_policy_raw_hr << ") "
                      << "policy_obs(" << joint_pos_rl(robot2policy_idx[1]) << ", "
                      << joint_pos_rl(robot2policy_idx[4]) << ", "
                      << joint_pos_rl(robot2policy_idx[7]) << ", "
                      << joint_pos_rl(robot2policy_idx[10]) << ")"
                      << std::endl;
        }

        current_obs_.setZero(obs_dim_);
        current_obs_ << base_omgea,
                        projected_gravity,
                        cmd_vel,
                        joint_pos_rl,
                        joint_vel_rl,
                        last_action;

        if (run_cnt_ % 50 == 0) {
            std::cout << "[PolicyObs] "
                      << "cmd_vel(" << cmd_vel(0) << ", " << cmd_vel(1) << ", " << cmd_vel(2) << ") "
                      << "grav(" << projected_gravity(0) << ", " << projected_gravity(1) << ", " << projected_gravity(2) << ") "
                      << "obs_HipY(" << joint_pos_rl(robot2policy_idx[1]) << ", "
                      << joint_pos_rl(robot2policy_idx[4]) << ", "
                      << joint_pos_rl(robot2policy_idx[7]) << ", "
                      << joint_pos_rl(robot2policy_idx[10]) << ")"
                      << std::endl;
        }

        std::array<int64_t, 2> input_shape{1, obs_dim_};

        Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
            memory_info_, 
            current_obs_.data(), current_obs_.size(), 
            input_shape.data(), input_shape.size());
        
        std::vector<Ort::Value> inputs;
        inputs.emplace_back(std::move(input_tensor));

        auto output_tensors = session_.Run(Ort::RunOptions{nullptr},
                                           input_names_.data(), 
                                           inputs.data(), 1,
                                           output_names_.data(), 1);

        float* action_data = output_tensors[0].GetTensorMutableData<float>();
        Eigen::Map<Eigen::MatrixXf> act(action_data, act_dim_, 1);
        action = VecXf(act);
        if (run_cnt_ % 50 == 0) {
            std::cout << "[RL原始策略输出|换算前] "
                      << "FL(" << action(0) << ", " << action(1) << ", " << action(2) << ") "
                      << "FR(" << action(3) << ", " << action(4) << ", " << action(5) << ") "
                      << "HL(" << action(6) << ", " << action(7) << ", " << action(8) << ") "
                      << "HR(" << action(9) << ", " << action(10) << ", " << action(11) << ")"
                      << std::endl;
            // policy 顺序下 Knee 为每腿第 3 个分量：FL=2, FR=5, HL=8, HR=11
            std::cout << "[RL原始策略输出|Knee换算前] "
                      << "FL_Knee=" << action(2) << " FR_Knee=" << action(5) << " HL_Knee=" << action(8)
                      << " HR_Knee=" << action(11) << std::endl;
        }
        // 对齐训练 rough_env_cfg.py:169 action clip={".*": (-1.0, 1.0)}
        for (int i = 0; i < act_dim_; ++i) {
            action(i) = std::clamp(action(i), -1.0f, 1.0f);
        }
        last_action = action;
        ++run_cnt_;
    }

    RobotAction GetRobotAction(const RobotBasicState& ro) override {
        RunPolicyInferenceUpdateLastAction(ro);

        const float hipy_offset_to_policy = coordinate_transform::HipYOffsetRad();

        for (int i = 0; i < act_dim_; ++i){//i是policy动作索引
            tmp_action(policy2robot_idx[i]) = action(i);
            tmp_action(policy2robot_idx[i]) *= action_scale_robot[policy2robot_idx[i]];
        }
        tmp_action += dof_pos_default_robot;//tmp_action是转换到机器人坐标系的动作，准备输出给机器人执行

        tmp_action(1) += hipy_offset_to_policy;   
        tmp_action(4) += hipy_offset_to_policy;   
        tmp_action(7) += hipy_offset_to_policy;   
        tmp_action(10) += hipy_offset_to_policy; 

        const float knee_support_offset = coordinate_transform::KneeSupportOffsetRad();
        if (knee_support_offset != 0.0f) {
            for (int knee_idx : coordinate_transform::kKneeJointIndices) {
                tmp_action(knee_idx) += knee_support_offset;
            }
        }

        // 三组链路打印-3：策略动作与当前关节误差（动作后坐标）
        if (run_cnt_ % 50 == 0) {
            VecXf pos_err = tmp_action - ro.joint_pos;
            std::cout << "[PolicyAct+Err] "
                      << "act_HipY(" << tmp_action(1) << ", " << tmp_action(4) << ", "
                      << tmp_action(7) << ", " << tmp_action(10) << ") "
                      << "act_Knee(" << tmp_action(2) << ", " << tmp_action(5) << ", "
                      << tmp_action(8) << ", " << tmp_action(11) << ") "
                      << "err_HipY(" << pos_err(1) << ", " << pos_err(4) << ", "
                      << pos_err(7) << ", " << pos_err(10) << ") "
                      << "err_Knee(" << pos_err(2) << ", " << pos_err(5) << ", "
                      << pos_err(8) << ", " << pos_err(11) << ") "
                      << "knee_bias=" << knee_support_offset
                      << std::endl;
        }

        // std::cout << tmp_action << std::endl;
        
        ra.goal_joint_pos = tmp_action;
        ra.goal_joint_vel = VecXf::Zero(act_dim_);
        ra.tau_ff = tau_ff_fixed_;
        ra.kp = kp_;
        ra.kd = kd_;

        return ra;
    }
};

#endif  // Mydog_TEST_POLICY_RUNNER_ONNX_HPP_

