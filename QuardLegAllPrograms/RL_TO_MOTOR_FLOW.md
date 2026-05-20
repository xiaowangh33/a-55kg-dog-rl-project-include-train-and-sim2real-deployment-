# RL策略到电机力矩的完整流程

## 数据流程图

```
RL策略推理 → 动作转换 → 位置到力矩转换 → 力矩发送到EtherCAT
```

## 涉及的文件和流程

### 1. 状态机层 - 调用策略
**文件**: `rl/state_machine/rl_control_state_onnx.hpp`

**关键函数**:
- `UpdateRobotObservation()` (40-65行): 更新机器人状态（IMU、关节位置、速度、力矩、用户命令）
- `PolicyRunner()` (67-85行): 策略运行线程
  - 调用 `policy_ptr_->GetRobotAction(rbs_)` 获取动作
  - 调用 `ra.ConvertToMat()` 转换为矩阵
  - 调用 `ri_ptr_->SetJointCommand(res)` 发送命令

**数据流**:
- 输入: `RobotBasicState` (包含IMU、关节状态、用户命令)
- 输出: `MatXf` (12x5矩阵: [kp, goal_pos, kd, goal_joint_vel, tau_ff])

---

### 2. 策略推理层 - ONNX模型推理
**文件**: `rl/run_policy/Mydog_test_policy_runner_onnx.hpp`

**关键函数**:
- `GetRobotAction()` (496-562行): 
  1. 构建观测向量 (45维):
     - base_omega (3维) * omega_scale_
     - projected_gravity (3维)
     - cmd_vel (3维)
     - joint_pos_rl (12维) - 减去默认位置
     - joint_vel_rl (12维) * dof_vel_scale_
     - last_action (12维)
  
  2. ONNX推理:
     - 输入: `current_obs_` (45维)
     - 输出: `action` (12维)
  
  3. 动作后处理:
     - 通过 `policy2robot_idx` 映射到机器人关节顺序
     - 应用 `action_scale_robot` 缩放
     - 加上 `dof_pos_default_robot` 默认位置
  
  4. 构建 `RobotAction`:
     - `goal_joint_pos`: 处理后的动作
     - `goal_joint_vel`: 零向量
     - `kp`: 30.0 (所有关节)
     - `kd`: 1.0 (所有关节)
     - `tau_ff`: 零向量

**数据流**:
- 输入: `RobotBasicState`
- 输出: `RobotAction` (包含goal_joint_pos, goal_joint_vel, kp, kd, tau_ff)

---

### 3. 动作转换层 - 转换为矩阵格式
**文件**: `rl/types/common_types.h`

**关键函数**:
- `RobotAction::ConvertToMat()` (55-61行):
  - 将 `RobotAction` 转换为 12x5 矩阵
  - 列0: kp
  - 列1: goal_joint_pos
  - 列2: kd
  - 列3: goal_joint_vel
  - 列4: tau_ff

**数据流**:
- 输入: `RobotAction`
- 输出: `MatXf` (12x5)

---

### 4. 硬件接口层 - 位置到力矩转换
**文件**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp`

**关键函数**:
- `SetJointCommand()` (814-843行):
  1. 保存命令参数 (kp, pos_cmd, kd, vel_cmd, tau_ff)
  2. **位置到力矩转换**:
     ```
     τ = kp*(q_d - q) + kd*(dq_d - dq) + τ_ff
     ```
  3. 线程安全地更新 `computed_tau_`

**数据流**:
- 输入: `MatXf` (12x5: [kp, goal_pos, kd, goal_joint_vel, tau_ff])
- 输出: `computed_tau_` (12维力矩向量，单位: Nm)

---

### 5. 力矩应用层 - 发送到EtherCAT
**文件**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp`

**关键函数**:
- `ApplyTorqueCommands()` (509-558行):
  1. 线程安全地读取 `computed_tau_`
  2. 对每个关节:
     - 位置限位检查
     - 力矩转换: Nm → 驱动器单位
       ```
       torque_raw = tau_nm * sign_flip * 1000.0 / rated_torque
       ```
     - 限制范围: ±1000
     - 通过映射表转换为电机索引
     - 调用 `ec_controller_->SetTargetTorque()`

**数据流**:
- 输入: `computed_tau_` (12维，单位: Nm)
- 输出: EtherCAT驱动器力矩命令 (驱动器单位: ±1000)

---

### 6. EtherCAT控制器层 - 发送PDO数据
**文件**: `rl/interface/robot/hardware/ethercat_motor_controller.hpp`

**关键函数**:
- `SetTargetTorque()` (925-931行): 设置目标力矩到电机数据结构
- `ControlLoop()` (896-927行): 控制循环
  - 每个周期调用 `SetTargetTorquePDO()` 发送PDO数据
  - 通过EtherCAT网络发送到驱动器

**数据流**:
- 输入: 驱动器单位力矩 (±1000)
- 输出: EtherCAT PDO数据包 → 电机驱动器

---

## 完整数据流路径

```
1. rl_control_state_onnx.hpp::PolicyRunner()
   ↓ UpdateRobotObservation() → RobotBasicState
   
2. Mydog_test_policy_runner_onnx.hpp::GetRobotAction()
   ↓ ONNX推理 → RobotAction
   
3. common_types.h::RobotAction::ConvertToMat()
   ↓ 转换为矩阵 → MatXf(12x5)
   
4. Mydog_integrated_hardware_interface.hpp::SetJointCommand()
   ↓ 位置到力矩转换 → computed_tau_ (12维, Nm)
   
5. Mydog_integrated_hardware_interface.hpp::ApplyTorqueCommands()
   ↓ 限位检查 + 单位转换 → torque_cmd (驱动器单位)
   
6. ethercat_motor_controller.hpp::SetTargetTorque()
   ↓ 设置到电机数据结构
   
7. ethercat_motor_controller.hpp::ControlLoop()
   ↓ 发送PDO数据 → EtherCAT网络 → 电机驱动器
```

## 关键参数

### 策略参数 (Mydog_test_policy_runner_onnx.hpp)
- `kp_`: 30.0 (所有关节)
- `kd_`: 1.0 (所有关节)
- `omega_scale_`: 0.25
- `dof_vel_scale_`: 0.05
- `action_scale_robot`: [0.125, 0.25, 0.25, ...] (每个关节不同)
- `decimation_`: 12 (策略运行频率降低12倍)

### 硬件参数 (Mydog_integrated_hardware_interface.hpp)
- `ENCODER_COUNTS_PER_REV`: 1572840 (编码器计数/圈)
- `POSITION_SCALE`: 2π / 1572840 (计数 → 弧度)
- `RATED_TORQUE`: 28.0 Nm (HipX, HipY) 或 65.0 Nm (Knee)
- 力矩转换公式: `torque_raw = tau_nm * 1000 / rated_torque`

## 控制频率

- 状态机主循环: ~2kHz (500μs周期)
- 策略推理: ~166Hz (decimation=12, 每12个周期运行一次)
- EtherCAT控制循环: 2kHz (500μs周期)
- 硬件接口控制循环: 1kHz (1ms周期)
