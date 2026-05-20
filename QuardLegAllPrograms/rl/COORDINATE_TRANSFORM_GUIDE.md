# 坐标系转换与数据流指南

## 目录
1. [概述](#概述)
2. [HipY关节的2.2弧度换算](#hipy关节的22弧度换算)
3. [符号反转（Sign Flip）机制](#符号反转sign-flip机制)
4. [完整数据流](#完整数据流)
5. [关键代码位置](#关键代码位置)
6. [调试与验证](#调试与验证)

---

## 概述

本系统涉及多个坐标系之间的转换，主要包括：

1. **HipY关节的2.2弧度换算**：机器人坐标系（站立程序）与RL策略坐标系之间的转换
2. **符号反转（Sign Flip）**：硬件电机转向与期望方向不一致时的符号校正

这些转换确保了：
- 站立程序能够正确设置机器人姿态
- RL策略能够正确观察机器人状态
- RL策略输出能够正确转换为机器人控制命令
- 硬件接口能够正确读取和发送关节数据

---

## HipY关节的2.2弧度换算

### 问题背景

**机器人坐标系**（站立程序使用）：
- 站立程序设置的HipY角度：**1.4弧度**（约80度）
- 这是电机编码器的实际物理角度

**RL策略坐标系**（训练时使用）：
- RL策略训练时的默认HipY角度：**-0.8弧度**
- 这是策略内部使用的坐标系

**换算关系**：
```
机器人坐标系HipY = RL策略坐标系HipY + 2.2
RL策略坐标系HipY = 机器人坐标系HipY - 2.2
```

### 统一配置（更标准的写法）





### 换算位置

#### 1. 策略输入转换（机器人坐标系 → 策略坐标系）

**文件**：`rl/run_policy/Mydog_test_policy_runner_onnx.hpp`

**位置**：`GetRobotAction()` 函数中，在计算策略观察值之前

**代码**：
```cpp
// ⚠️ 重要：HipY关节编码换算 - 在输入策略之前，将机器人坐标系的HipY转换为策略坐标系
// 机器人坐标系：站立程序设置的HipY=1.4
// 策略坐标系：训练时的HipY=-0.8
// 换算量：1.4 - (-0.8) = 2.2
// HipY关节索引：1(FL), 4(FR), 7(HL), 10(HR)
const float hipy_offset_to_policy = -coordinate_transform::kHipYOffsetRad;  // 机器人坐标系 -> 策略坐标系（减去HipY偏置）
joint_pos_rl(1) += hipy_offset_to_policy;   // FL_HipY: 1.4 -> -0.8
joint_pos_rl(4) += hipy_offset_to_policy;   // FR_HipY: 1.4 -> -0.8
joint_pos_rl(7) += hipy_offset_to_policy;   // HL_HipY: 1.1 -> -1.1
joint_pos_rl(10) += hipy_offset_to_policy;  // HR_HipY: 1.2 -> -1.0

joint_pos_rl -= dof_pos_default_policy;  // 然后减去策略默认值
```

**作用**：将机器人当前HipY位置（1.4）转换为策略坐标系（-0.8），使策略观察到的输入在正常范围内。

#### 2. 策略输出转换（策略坐标系 → 机器人坐标系）

**文件**：`rl/state_machine/rl_control_state_onnx.hpp`

**位置**：`PolicyRunner()` 函数中，在策略输出后、发送命令前

**代码**：
```cpp
auto ra = policy_ptr_->GetRobotAction(rbs_);
MatXf res = ra.ConvertToMat();

// HipY关节编码换算：RL输出的HipY需要加上2.2弧度
// 例如：RL输出-0.8 → 实际输出1.4（-0.8 + 2.2 = 1.4）
// HipY关节索引：1(FL), 4(FR), 7(HL), 10(HR)
const float hipy_offset = coordinate_transform::HIPY_OFFSET_RAD;
res(1, 1) += hipy_offset;   // FL_HipY
res(4, 1) += hipy_offset;   // FR_HipY
res(7, 1) += hipy_offset;   // HL_HipY
res(10, 1) += hipy_offset;  // HR_HipY
```

**作用**：将策略输出的HipY（策略坐标系）转换为机器人坐标系，使其能够正确控制机器人。

#### 3. 默认值配置

**文件**：`rl/run_policy/Mydog_test_policy_runner_onnx.hpp`

**位置**：构造函数中

**代码**：
```cpp
dof_pos_default_policy.setZero(12);
// ⚠️ 重要：Knee的默认值应该与站立程序的最终姿态一致（1.3），而不是训练时的1.2
// 这样策略观察到的状态与训练时一致，避免输出异常动作
dof_pos_default_policy <<  0.0000, -0.8000, 1.3000,  // FL: HipX=0, HipY=-0.8, Knee=1.3
                           0.0000, -0.8000, 1.3000,  // FR: HipX=0, HipY=-0.8, Knee=1.3
                           0.0000, -0.8000, 1.3000,  // HL: HipX=0, HipY=-0.8, Knee=1.3
                           0.0000, -0.8000, 1.3000;  // HR: HipX=0, HipY=-0.8, Knee=1.3

dof_pos_default_robot.setZero(12);
// ⚠️ 重要：HipY保持训练时的原始值-0.8，换算2.2在rl_control_state_onnx.hpp中统一处理
// 如果这里改成1.4，会导致在rl_control_state_onnx.hpp中重复加2.2，产生异常值
// Knee值：1.3（与站立程序姿态一致）
dof_pos_default_robot <<  0.0000, -0.8000, 1.3000,  // FL: HipX=0, HipY=-0.8（训练时原始值）, Knee=1.3
                          0.0000, -0.8000, 1.3000,  // FR: HipX=0, HipY=-0.8（训练时原始值）, Knee=1.3
                          0.0000, -0.8000, 1.3000,  // HL: HipX=0, HipY=-0.8（训练时原始值）, Knee=1.3
                          0.0000, -0.8000, 1.3000;  // HR: HipX=0, HipY=-0.8（训练时原始值）, Knee=1.3
```

**说明**：
- `dof_pos_default_policy`：策略观察时使用的默认值（策略坐标系）
- `dof_pos_default_robot`：策略输出时使用的默认值（策略坐标系，后续会加上2.2转换为机器人坐标系）

---

## 符号反转（Sign Flip）机制

### 问题背景

由于硬件电机的安装方向或编码器定义，某些关节的正方向可能与期望方向相反。符号反转机制通过乘以`-1`来校正这种差异。

### 硬件接口符号反转

**文件**：`rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp`

**配置**：
```cpp
static constexpr int JOINT_SIGN_FLIP_MAP[12] = {
    -1,   // 关节0 (FL_HipX)   - 1=正常, -1=反转
    1,    // 关节1 (FL_HipY)   - 1=正常, -1=反转
    -1,   // 关节2 (FL_Knee)   - 1=正常, -1=反转
    1,    // 关节3 (FR_HipX)   - 1=正常, -1=反转
    1,    // 关节4 (FR_HipY)   - 1=正常, -1=反转
    1,    // 关节5 (FR_Knee)   - 1=正常, -1=反转
    -1,   // 关节6 (HL_HipX)   - 1=正常, -1=反转
    1,    // 关节7 (HL_HipY)   - 1=正常, -1=反转
    1,    // 关节8 (HL_Knee)   - 1=正常, -1=反转
    -1,   // 关节9 (HR_HipX)   - 1=正常, -1=反转
    -1,   // 关节10 (HR_HipY)  - 1=正常, -1=反转
    -1    // 关节11 (HR_Knee)  - 1=正常, -1=反转
};
```

**应用位置**：

1. **读取电机状态时**（`ReadMotorStates()`）：
   ```cpp
   int sign_flip = GetSignFlip((int)i);
   joint_pos_(i) = pos_counts * POSITION_SCALE * sign_flip;  // 位置应用符号反转
   joint_tau_(i) = tau_raw * rated_torque / 1000.0 * sign_flip;  // 力矩应用符号反转
   ```

2. **发送关节命令时**（`SetJointCommand()`）：
   ```cpp
   int sign_flip = GetSignFlip(i);
   pos_cmd_(i) = input(i, 1) * sign_flip;  // 位置命令应用符号反转
   vel_cmd_(i) = input(i, 3) * sign_flip;  // 速度命令应用符号反转
   ```

### 仿真接口符号反转

**文件**：`rl/interface/robot/simulation/pybullet_interface.hpp`

**配置**：
```cpp
static constexpr int SIM_JOINT_SIGN_FLIP_MAP[12] = {
    1,    // 关节0 (FL_HipX)   - 仿真中正常方向
    -1,   // 关节1 (FL_HipY)   - 仿真中正常方向
    1,    // 关节2 (FL_Knee)   - 仿真中正常方向
    1,    // 关节3 (FR_HipX)   - 仿真中正常方向
    -1,   // 关节4 (FR_HipY)   - 仿真中正常方向
    1,    // 关节5 (FR_Knee)   - 仿真中正常方向
    1,    // 关节6 (HL_HipX)   - 仿真中正常方向
    -1,   // 关节7 (HL_HipY)   - 仿真中正常方向
    1,    // 关节8 (HL_Knee)   - 仿真中正常方向
    1,    // 关节9 (HR_HipX)   - 仿真中正常方向
    -1,   // 关节10 (HR_HipY)  - 仿真中正常方向
    1     // 关节11 (HR_Knee)  - 仿真中正常方向
};
```

**应用位置**：

1. **接收仿真数据时**（`ReceiveRobotData()`）：
   ```cpp
   for(int i = 0; i < dof_num_; ++i){
       int sign_flip = GetSimSignFlip(i);
       joint_pos_(i) = raw_joint_pos(i) * sign_flip;
       joint_vel_(i) = raw_joint_vel(i) * sign_flip;
       joint_tau_(i) = raw_joint_tau(i) * sign_flip;
   }
   ```

2. **发送关节命令时**（`SendJointCmd()`）：
   ```cpp
   for(int i = 0; i < dof_num_; ++i){
       int sign_flip = GetSimSignFlip(i);
       data[i + 1*dof_num_] = joint_cmd_(i, 1) * sign_flip;  // goal_pos
       data[i + 3*dof_num_] = joint_cmd_(i, 3) * sign_flip;  // goal_joint_vel
       data[i + 4*dof_num_] = joint_cmd_(i, 4) * sign_flip;  // tau_ff
   }
   ```

### 符号反转的作用

- **统一坐标系**：确保所有关节数据（位置、速度、力矩）都在同一坐标系下
- **正确计算误差**：使位置误差计算正确，从而产生正确的控制力矩
- **硬件兼容**：适应不同硬件的安装方向和编码器定义

---

## 完整数据流

### 1. 站立程序 → RL控制切换

```
站立程序设置HipY = 1.4 (机器人坐标系)
    ↓
机器人接口读取: joint_pos = 1.4
    ↓
RL控制状态进入: 记录初始位置 last_joint_cmd_ = 1.4
    ↓
策略输入转换: joint_pos_rl = 1.4 - 2.2 = -0.8 (策略坐标系)
    ↓
策略观察: obs = (joint_pos_rl - dof_pos_default_policy) = (-0.8 - (-0.8)) = 0.0
    ↓
策略输出: action = -0.8 (策略坐标系)
    ↓
策略输出转换: goal_pos = -0.8 + 2.2 = 1.4 (机器人坐标系)
    ↓
平滑过渡: smoothed_pos = 1.4 * (1-alpha) + 1.4 * alpha = 1.4
    ↓
发送命令: SetJointCommand(goal_pos = 1.4)
```

### 2. RL控制循环

```
策略观察:
  机器人位置: joint_pos = 1.4 (机器人坐标系)
    ↓
  转换为策略坐标系: joint_pos_rl = 1.4 - 2.2 = -0.8
    ↓
  减去默认值: joint_pos_rl - dof_pos_default_policy = -0.8 - (-0.8) = 0.0
    ↓
  输入策略: obs = [..., 0.0, ...]
    ↓
策略输出:
  策略输出: action = -0.5 (策略坐标系，相对于默认值-0.8)
    ↓
  加上默认值: tmp_action = -0.5 + (-0.8) = -1.3
    ↓
  转换为机器人坐标系: goal_pos = -1.3 + 2.2 = 0.9
    ↓
  应用符号反转: goal_pos_flipped = 0.9 * sign_flip
    ↓
  发送命令: SetJointCommand(goal_pos_flipped)
```

### 3. 硬件接口数据流

```
读取电机状态:
  编码器计数: pos_counts = 1000000
    ↓
  转换为弧度: pos_rad = pos_counts * POSITION_SCALE
    ↓
  应用符号反转: joint_pos = pos_rad * sign_flip
    ↓
  返回: GetJointPosition() = joint_pos

发送关节命令:
  接收命令: goal_pos (已应用HipY换算和符号反转)
    ↓
  计算位置误差: error = goal_pos - joint_pos
    ↓
  计算力矩: tau = kp * error + kd * (goal_joint_vel - joint_vel) + tau_ff
    ↓
  转换为驱动器单位: torque_raw = tau * 1000.0 / rated_torque * sign_flip
    ↓
  发送到电机: SetTorque(torque_raw)
```

### 4. 仿真接口数据流

```
接收仿真数据:
  Python发送: raw_joint_pos = -1.4 (仿真坐标系)
    ↓
  应用符号反转: joint_pos = -1.4 * (-1) = 1.4 (统一坐标系)
    ↓
  返回: GetJointPosition() = 1.4

发送关节命令:
  接收命令: goal_pos = 1.4 (已应用HipY换算)
    ↓
  应用符号反转: goal_pos_flipped = 1.4 * (-1) = -1.4 (仿真坐标系)
    ↓
  发送到Python: sendto(goal_pos_flipped)
```

---

## 关键代码位置

### HipY换算相关

| 功能 | 文件 | 函数/位置 | 说明 |
|------|------|-----------|------|
| 策略输入转换 | `rl/run_policy/Mydog_test_policy_runner_onnx.hpp` | `GetRobotAction()` | 机器人坐标系 → 策略坐标系（-2.2） |
| 策略输出转换 | `rl/state_machine/rl_control_state_onnx.hpp` | `PolicyRunner()` | 策略坐标系 → 机器人坐标系（+2.2） |
| 默认值配置 | `rl/run_policy/Mydog_test_policy_runner_onnx.hpp` | 构造函数 | `dof_pos_default_policy`和`dof_pos_default_robot` |
| 站立程序设置 | `rl/state_machine/standup_state.hpp` | `StandUpState` | `hipy_front_left = 1.4`, `hipy_front_right = 1.4` |

### 符号反转相关

| 功能 | 文件 | 函数/位置 | 说明 |
|------|------|-----------|------|
| 硬件符号反转配置 | `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp` | `JOINT_SIGN_FLIP_MAP` | 硬件接口符号反转映射 |
| 硬件读取应用 | `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp` | `ReadMotorStates()` | 读取时应用符号反转 |
| 硬件发送应用 | `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp` | `SetJointCommand()` | 发送时应用符号反转 |
| 仿真符号反转配置 | `rl/interface/robot/simulation/pybullet_interface.hpp` | `SIM_JOINT_SIGN_FLIP_MAP` | 仿真接口符号反转映射 |
| 仿真读取应用 | `rl/interface/robot/simulation/pybullet_interface.hpp` | `ReceiveRobotData()` | 读取时应用符号反转 |
| 仿真发送应用 | `rl/interface/robot/simulation/pybullet_interface.hpp` | `SendJointCmd()` | 发送时应用符号反转 |

---

## 调试与验证

### 调试输出

#### 1. HipY换算调试

在`rl_control_state_onnx.hpp`中，每50次策略调用会打印：
```
[HipY换算调试] 换算前: FL=-0.8, FR=-0.8, HL=-0.8, HR=-0.8
[HipY换算调试] 换算后: FL=1.4, FR=1.4, HL=1.4, HR=1.4
[HipY换算调试] 实际位置: FL=1.4, FR=1.4, HL=1.1, HR=1.2
```

#### 2. 平滑过渡调试

在`rl_control_state_onnx.hpp`中，前10步和每10步会打印：
```
[平滑过渡] 步骤=0, alpha=0.0, FL_HipY: 起始=1.4, 目标=1.4, 平滑=1.4
[平滑过渡] FR_HipY: 起始=1.2, 目标=1.4, 平滑=1.2
```

#### 3. RL控制进入调试

在`rl_control_state_onnx.hpp`中，进入RL控制时会打印：
```
========== [RL控制进入] 初始关节位置 ==========
FL: HipX=0.0, HipY=1.4, Knee=1.3
FR: HipX=-0.0, HipY=1.2, Knee=1.3
HL: HipX=0.0, HipY=1.1, Knee=1.3
HR: HipX=0.0, HipY=1.2, Knee=1.3
==========================================
```

### 验证检查点

1. **策略输入验证**：
   - 检查策略观察到的HipY是否在合理范围内（约-1.0到0.5）
   - 如果观察到2.2这样的异常值，说明输入转换有问题

2. **策略输出验证**：
   - 检查策略输出的HipY（换算前）是否在合理范围内（约-1.0到0.5）
   - 检查换算后的HipY是否接近实际位置（约1.0到1.6）

3. **平滑过渡验证**：
   - 检查平滑过渡的起始值是否等于站立程序的最终位置
   - 检查平滑过渡的目标值是否等于策略输出（换算后）
   - 检查平滑过渡是否平滑（没有突然跳跃）

4. **符号反转验证**：
   - 检查位置误差是否合理（不应该有异常大的误差）
   - 检查力矩方向是否正确（不应该有异常大的力矩）

### 常见问题

#### Q1: 策略输出的HipY是-2.2这样的异常值

**原因**：策略观察到的输入异常（可能是2.2这样的值）

**解决**：检查策略输入转换是否正确应用（`joint_pos_rl -= 2.2`）

#### Q2: 换算后的HipY是-4.43这样的异常值

**原因**：重复应用了2.2换算

**解决**：确保`dof_pos_default_robot`的HipY保持为-0.8，不要改成1.4

#### Q3: 前腿突然收起

**原因**：策略输入转换不正确，导致策略观察到异常输入

**解决**：在策略输入之前，确保正确应用了-2.2换算

#### Q4: 位置误差异常大

**原因**：符号反转配置不正确

**解决**：检查`JOINT_SIGN_FLIP_MAP`或`SIM_JOINT_SIGN_FLIP_MAP`配置是否正确

---

## 总结

本系统的坐标系转换机制确保了：

1. **站立程序**能够使用机器人坐标系（HipY=1.4）正确设置姿态
2. **RL策略**能够使用策略坐标系（HipY=-0.8）正确观察和输出
3. **硬件接口**能够通过符号反转统一坐标系
4. **平滑过渡**能够从站立姿态平滑切换到RL控制

关键原则：
- **策略输入**：机器人坐标系 → 策略坐标系（-2.2）
- **策略输出**：策略坐标系 → 机器人坐标系（+2.2）
- **符号反转**：在硬件/仿真接口层面统一处理
- **默认值**：保持策略训练时的原始值（-0.8），不要修改

遵循这些原则，可以确保整个系统的坐标系一致性。
