# 仿真与硬件站立程序差异说明

## 📋 概述

仿真和硬件**使用相同的 `StandUpState` 代码**，但由于环境差异，行为可能不同。本文档说明这些差异及如何调整。

## 🔍 主要差异

### 1. 时间戳差异

#### 硬件模式
- **时间戳来源**：EtherCAT 主站时钟或系统时钟
- **时间单位**：实际秒数
- **特点**：时间流逝与真实时间一致

#### 仿真模式
- **时间戳来源**：`runCnt * 0.001`（仿真步数 × 时间步长）
- **时间单位**：仿真秒数
- **特点**：
  - 如果仿真运行速度慢，时间戳增长会变慢
  - 如果仿真运行速度快，时间戳增长会变快
  - 可能导致站立程序的时间感知不同

**代码位置**：
```python
# pybullet_simulation.py
self.timestamp = runCnt * 0.001  # 每步增加 0.001 秒
```

```cpp
// pybullet_interface.hpp
virtual double GetInterfaceTimeStamp(){
    return run_time_;  // 从 Python 接收的时间戳
}
```

### 2. 关节位置读取差异

#### 硬件模式
- **数据来源**：编码器读数 → 转换为弧度
- **特点**：
  - 可能有编码器噪声
  - 需要符号反转处理（`JOINT_SIGN_FLIP_MAP`）
  - 有位置限位保护

#### 仿真模式
- **数据来源**：PyBullet 物理引擎直接读取
- **特点**：
  - 数据更理想化，无噪声
  - 使用独立的符号反转配置（`SIM_JOINT_SIGN_FLIP_MAP`）
  - 无硬件限位，但有 URDF 定义的关节限位

### 3. 控制响应差异

#### 硬件模式
- **PD 控制**：需要较大的 `kp` 增益来克服摩擦力、惯性等
- **前腿增益**：`kp * 1.2 * 3.5 = kp * 4.2`（防止前倒）
- **后腿增益**：`kp * 1.2 * 2.3 = kp * 2.76`（增加力度）
- **特点**：需要更大的力矩来驱动实际电机

#### 仿真模式
- **PD 控制**：理想化的物理引擎，摩擦力较小
- **使用相同的增益**：代码中硬编码的增益值
- **特点**：
  - 可能响应过快，导致动作不自然
  - 或响应过慢，导致动作迟缓

**代码位置**：
```cpp
// standup_state.hpp:284-297
float front_leg_kp_scale = 3.5f;  // 前腿kp增益
float back_leg_kp_scale = 2.3f;   // 后腿kp增益
float base_kp_scale = 1.2f;       // 基础kp增益
```

### 4. 初始状态差异

#### 硬件模式
- **初始位置**：从编码器读取的实际位置
- **特点**：可能在任何姿态（站立、趴下、侧躺等）

#### 仿真模式
- **初始位置**：URDF 中定义的初始姿态
- **代码位置**：
```python
# pybullet_simulation.py
initJointPos = {
    "Mydog": [0, -1.35453, 2.54948] * 4,  # 每条腿3个关节
}
```
- **特点**：初始姿态固定，可能与硬件不同

## ⚙️ 当前站立程序配置

### 时间参数

```cpp
// standup_state.hpp
float reset_duration_ = 15.0;  // 第一阶段：调整姿态时间（秒）
float rise_duration_  = 22.0;  // 第二阶段：站起时间（秒，当前未使用）
```

**注意**：当前代码只使用第一阶段（`reset_duration_`），第二阶段代码已注释或未实现。

### 目标关节位置

```cpp
// standup_state.hpp:104-112
goal_joint_pos_ <<
    // FL (左前)
    hipx_front, hipy_front_left, knee_front,
    // FR (右前)
    -hipx_front, hipy_front_right, knee_front,
    // HL (左后)
    hipx_back, hipy, knee_back,
    // HR (右后)
    -hipx_back, hipy, knee_back;
```

**具体值**：
- `hipx_front = 0.0`（前腿外展角）
- `hipx_back = 0.0`（后腿外展角）
- `hipy = 1.8`（后腿 HipY，约 103 度）
- `hipy_front_left = 1.6`（左前腿 HipY）
- `hipy_front_right = 1.8`（右前腿 HipY）
- `knee_front = 1.6`（前腿膝关节，约 91.7 度）
- `knee_back = 1.6`（后腿膝关节，约 91.7 度）

### 延迟控制

```cpp
// standup_state.hpp:182-192
float front_leg_delay = 0.0f;              // 前腿立即开始
float back_leg_delay_ratio = 0.10f;        // 后腿延迟 10% 时间
float front_knee_delay_ratio = 0.10f;      // 前腿小腿延迟 10% 时间
float back_knee_delay_after_back_leg_ratio = 0.05f;  // 后腿小腿额外延迟 5%
```

## 🔧 仿真专用调整建议

### 1. 调整时间参数（如果动作太快或太慢）

如果仿真中站立动作太快，可以增加 `reset_duration_`：

```cpp
// standup_state.hpp:124
reset_duration_ = 20.0;  // 增加到 20 秒，让动作更慢
```

如果动作太慢，可以减少：

```cpp
reset_duration_ = 10.0;  // 减少到 10 秒，让动作更快
```

### 2. 调整 PD 增益（如果响应不自然）

如果仿真中动作过于激烈，可以减少增益：

```cpp
// standup_state.hpp:285-287
float front_leg_kp_scale = 2.0f;  // 从 3.5 降低到 2.0
float back_leg_kp_scale = 1.5f;   // 从 2.3 降低到 1.5
float base_kp_scale = 1.0f;       // 从 1.2 降低到 1.0
```

如果动作太慢或无力，可以增加增益。

### 3. 调整目标关节位置（如果最终姿态不对）

如果仿真中最终姿态与预期不同，可以调整目标位置：

```cpp
// standup_state.hpp:29-33
float hipy = 1.6;              // 调整后腿 HipY
float hipy_front_left = 1.4;   // 调整左前腿 HipY
float hipy_front_right = 1.6;  // 调整右前腿 HipY
float knee_front = 1.4;        // 调整前腿膝关节
float knee_back = 1.4;          // 调整后腿膝关节
```

### 4. 检查初始关节位置

确保仿真的初始位置与硬件一致：

```python
# pybullet_simulation.py:31-33
initJointPos = {
    "Mydog": [0, -1.35453, 2.54948] * 4,  # 根据实际硬件调整
}
```

## 🐛 常见问题

### 问题 1：仿真中站立动作太快

**可能原因**：
- 仿真时间步长太小，导致时间戳增长过快
- PD 增益太大

**解决方案**：
1. 检查 Python 仿真的时间步长：`p.setTimeStep(0.001)` 应该是 0.001 秒
2. 减少 PD 增益（见上方建议）
3. 增加 `reset_duration_` 时间

### 问题 2：仿真中站立动作太慢

**可能原因**：
- 仿真运行速度慢（CPU/GPU 性能问题）
- PD 增益太小
- 时间参数设置太大

**解决方案**：
1. 使用无头模式：`p.connect(p.DIRECT)` 而不是 `p.connect(p.GUI)`
2. 增加 PD 增益
3. 减少 `reset_duration_` 时间

### 问题 3：仿真中机器人倒下

**可能原因**：
- 初始姿态不对
- 目标关节位置不合理
- PD 增益不合适

**解决方案**：
1. 检查初始关节位置配置
2. 调整目标关节位置
3. 调整 PD 增益（特别是前腿增益）

### 问题 4：仿真中动作不流畅

**可能原因**：
- UDP 通信延迟
- 时间步长不一致
- 控制频率不匹配

**解决方案**：
1. 确保 Python 和 C++ 的时间步长一致（0.001 秒）
2. 检查 UDP 通信是否正常
3. 确保控制频率匹配（1000 Hz）

## 📊 调试技巧

### 1. 打印时间戳

在 `standup_state.hpp` 的 `Run()` 方法中添加：

```cpp
std::cout << "[StandUp] Current time: " << current_t 
          << " / " << reset_duration_ << " seconds" << std::endl;
```

### 2. 打印关节位置

```cpp
std::cout << "[StandUp] Planning pos: " << planning_joint_pos.transpose() << std::endl;
std::cout << "[StandUp] Current pos: " << current_joint_pos_.transpose() << std::endl;
```

### 3. 打印 PD 增益

```cpp
std::cout << "[StandUp] Kp scaled: " << kp_scaled.transpose() << std::endl;
```

## 📝 总结

1. **仿真和硬件使用相同的代码**，但环境差异导致行为不同
2. **主要差异**：时间戳、关节读取、控制响应、初始状态
3. **调整方法**：修改时间参数、PD 增益、目标位置
4. **建议**：在仿真中验证算法逻辑，最终在硬件上测试和微调

---

**最后更新**：2024-12-19  
**版本**：1.0
