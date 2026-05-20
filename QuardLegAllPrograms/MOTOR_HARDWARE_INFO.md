# 电机底层硬件信息清单

本文档列出程序中所有电机相关的底层配置信息，包括换算关系、消息格式、旋转方向等。

---

## 一、电机额定力矩配置

### 1.1 额定力矩定义

**文件位置**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:86-101`

```cpp
// 关节顺序：FL_HipX, FL_HipY, FL_Knee, FR_HipX, FR_HipY, FR_Knee, 
//           HL_HipX, HL_HipY, HL_Knee, HR_HipX, HR_HipY, HR_Knee
// 前两个关节（HipX, HipY）：28 Nm，第三个关节（Knee）：65 Nm

static constexpr double RATED_TORQUE_FL_HipX = 28.0;   // 关节0
static constexpr double RATED_TORQUE_FL_HipY = 28.0;   // 关节1
static constexpr double RATED_TORQUE_FL_Knee = 65.0;   // 关节2
static constexpr double RATED_TORQUE_FR_HipX = 28.0;   // 关节3
static constexpr double RATED_TORQUE_FR_HipY = 28.0;   // 关节4
static constexpr double RATED_TORQUE_FR_Knee = 65.0;   // 关节5
static constexpr double RATED_TORQUE_HL_HipX = 28.0;   // 关节6
static constexpr double RATED_TORQUE_HL_HipY = 28.0;   // 关节7
static constexpr double RATED_TORQUE_HL_Knee = 65.0;   // 关节8
static constexpr double RATED_TORQUE_HR_HipX = 28.0;   // 关节9
static constexpr double RATED_TORQUE_HR_HipY = 28.0;   // 关节10
static constexpr double RATED_TORQUE_HR_Knee = 65.0;   // 关节11
```

**如何修改**: 如果实际硬件额定力矩不同，修改这些常量值。

---

## 二、编码器分辨率配置

### 2.1 编码器分辨率

**文件位置**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:104-105`

```cpp
static constexpr double ENCODER_COUNTS_PER_REV = 1572840.0;  // 编码器计数/圈
static constexpr double POSITION_SCALE = 2.0 * M_PI / ENCODER_COUNTS_PER_REV;  // 计数 -> 弧度
```

**注意**: 
- 当前配置：1572840 counts/圈
- 在`motor/ec_sample_torque/ec_sample_sea_true.c`中提到Biss C编码器：单圈17位 = 131072 counts/圈
- 如果实际硬件不同，需要修改 `ENCODER_COUNTS_PER_REV`

**如何修改**: 根据实际编码器规格修改 `ENCODER_COUNTS_PER_REV` 值。

---

## 三、单位换算关系

### 3.1 位置换算（编码器计数 ↔ 弧度）

**文件位置**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:384`

```cpp
// 编码器计数 → 弧度
joint_pos_(i) = pos_counts * POSITION_SCALE;
// 其中 POSITION_SCALE = 2π / 1572840
```

**换算公式**:
- **计数 → 弧度**: `rad = counts × 2π / 1572840`
- **弧度 → 计数**: `counts = rad × 1572840 / 2π`

### 3.2 力矩换算（驱动器单位 ↔ Nm）

**读取力矩**（驱动器单位 → Nm）:
**文件位置**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:387-389`

```cpp
// 驱动器单位 → Nm
double rated_torque = GetRatedTorque(i);
joint_tau_(i) = tau_raw * rated_torque / 1000.0;
```

**发送力矩**（Nm → 驱动器单位）:
**文件位置**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:436-443`

```cpp
// Nm → 驱动器单位
double rated_torque = GetRatedTorque(i);
double torque_raw = torque_nm * 1000.0 / rated_torque;

// 限制范围：±1000对应±额定力矩
int16_t torque_cmd = (int16_t)torque_raw;
if (torque_cmd > 1000) torque_cmd = 1000;
if (torque_cmd < -1000) torque_cmd = -1000;
```

**换算公式**:
- **驱动器单位 → Nm**: `tau_nm = torque_raw × rated_torque / 1000`
- **Nm → 驱动器单位**: `torque_raw = tau_nm × 1000 / rated_torque`
- **驱动器单位范围**: -1000 到 +1000（对应 -额定力矩 到 +额定力矩）

**如何修改**: 
- 如果驱动器单位范围不是±1000，修改限制值（第442-443行）
- 如果换算公式不同，修改第438行的公式

### 3.3 速度计算

**文件位置**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:393-401`

```cpp
// 通过位置差分计算速度
auto dt = std::chrono::duration_cast<std::chrono::microseconds>(now - last_time_).count() / 1e6;
if (dt > 0.001) {  // 至少1ms
    joint_vel_(i) = (joint_pos_(i) - last_pos_(i)) / dt;  // rad/s
}
```

**注意**: 速度通过位置差分计算，单位 rad/s。

---

## 四、EtherCAT消息格式（PDO）

### 4.1 PDO映射配置

**文件位置**: `rl/interface/robot/hardware/ethercat_motor_controller.hpp:308-311`

```cpp
// 配置Fixed PDO
uint32_t rxpdo_list[] = { 0x1605 };  // 接收PDO（从电机读取）
uint32_t txpdo_list[] = { 0x1A02 };  // 发送PDO（向电机发送）
```

### 4.2 输入PDO (0x1605) - 从电机读取

**文件位置**: `rl/interface/robot/hardware/ethercat_motor_controller.hpp:107-108, 175-178`

| 偏移 | 大小 | 类型 | 名称 | 说明 |
|------|------|------|------|------|
| 0 | 4字节 | int32_t | actual_position | 实际位置（编码器计数） |
| 4 | 2字节 | int16_t | actual_torque | 实际力矩（驱动器单位） |
| 6 | 2字节 | uint16_t | status_word | 状态字（CiA-402） |
| 8 | 1字节 | int8_t | mode_display | 模式显示 |

**如何修改**: 如果PDO映射不同，修改 `MotorData` 结构体中的偏移量（第107-108行）。

### 4.3 输出PDO (0x1A02) - 向电机发送

**文件位置**: `rl/interface/robot/hardware/ethercat_motor_controller.hpp:109-111`

| 偏移 | 大小 | 类型 | 名称 | 说明 |
|------|------|------|------|------|
| 0 | 4字节 | int32_t | target_position | 目标位置（编码器计数） |
| 4 | 4字节 | int32_t | target_velocity | 目标速度 |
| 8 | 2字节 | int16_t | target_torque | 目标力矩（驱动器单位） |
| 10 | 2字节 | uint16_t | max_torque | 最大力矩 |
| 12 | 2字节 | uint16_t | control_word | 控制字（CiA-402） |
| 14 | 1字节 | int8_t | mode_of_operation | 操作模式 |

**如何修改**: 如果PDO映射不同，修改 `MotorData` 结构体中的偏移量（第109-111行）。

### 4.4 EtherCAT对象字典地址

**文件位置**: `rl/interface/robot/hardware/ethercat_motor_controller.hpp:31-40`

```cpp
#define OBJ_CONTROL_WORD     0x6040  // 控制字
#define OBJ_STATUS_WORD      0x6041  // 状态字
#define OBJ_MODE_OF_OP       0x6060  // 操作模式
#define OBJ_MODE_OF_OP_DISP  0x6061  // 模式显示
#define OBJ_ACTUAL_POS       0x6064  // 实际位置
#define OBJ_TARGET_POS       0x607A  // 目标位置
#define OBJ_TARGET_TORQUE    0x6071  // 目标力矩
#define OBJ_TORQUE_ACTUAL    0x6077  // 实际力矩
#define OBJ_MAX_TORQUE       0x6072  // 最大力矩
#define OBJ_MAX_MOTOR_SPEED  0x6080  // 最大电机速度
```

### 4.5 EtherCAT操作模式

**文件位置**: `rl/interface/robot/hardware/ethercat_motor_controller.hpp:42-45`

```cpp
#define MODE_PROFILE_POSITION  1  // Profile Position模式
#define MODE_PROFILE_VELOCITY  3  // Profile Velocity模式
#define MODE_PROFILE_TORQUE    4  // Profile Torque模式（当前使用）
#define MODE_CSP               8  // Cyclic Synchronous Position模式
```

**当前使用**: `MODE_PROFILE_TORQUE` (模式4)

**如何修改**: 如果需要使用其他模式，修改 `SetMotorModePDO` 函数中的模式值。

### 4.6 CiA-402控制字和状态字

**控制字** (`rl/interface/robot/hardware/ethercat_motor_controller.hpp:47-53`):
```cpp
#define CW_SHUTDOWN           0x0006  // 关闭
#define CW_SWITCH_ON          0x0007  // 开启
#define CW_DISABLE_VOLTAGE    0x0000  // 禁用电压
#define CW_QUICK_STOP         0x0002  // 快速停止
#define CW_ENABLE_OPERATION   0x000F  // 使能操作
#define CW_NEW_SETPOINT       0x001F  // 新设定点
#define CW_FAULT_RESET        0x0080  // 故障复位
```

**状态字** (`rl/interface/robot/hardware/ethercat_motor_controller.hpp:55-58`):
```cpp
#define STATUS_READY_TO_SWITCH_ON  0x0040  // 准备开启
#define STATUS_SWITCHED_ON         0x0021  // 已开启
#define STATUS_OPERATION_ENABLED   0x0237  // 操作已使能
#define STATUS_FAULT               0x0008  // 故障
```

---

## 五、关节顺序和映射

### 5.1 关节顺序定义

**文件位置**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:87-88`

```cpp
// 关节顺序：FL_HipX, FL_HipY, FL_Knee, FR_HipX, FR_HipY, FR_Knee, 
//           HL_HipX, HL_HipY, HL_Knee, HR_HipX, HR_HipY, HR_Knee
```

**关节索引映射**:
- 关节0: FL_HipX (左前髋X)
- 关节1: FL_HipY (左前髋Y)
- 关节2: FL_Knee (左前膝)
- 关节3: FR_HipX (右前髋X)
- 关节4: FR_HipY (右前髋Y)
- 关节5: FR_Knee (右前膝)
- 关节6: HL_HipX (左后髋X)
- 关节7: HL_HipY (左后髋Y)
- 关节8: HL_Knee (左后膝)
- 关节9: HR_HipX (右后髋X)
- 关节10: HR_HipY (右后髋Y)
- 关节11: HR_Knee (右后膝)

### 5.2 RL策略中的关节顺序

**文件位置**: `rl/run_policy/Mydog_test_policy_runner_onnx.hpp:365-375`

```cpp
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
```

**注意**: 当前 `robot_order` 和 `policy_order` 相同，如果不同需要索引映射。

**如何修改**: 如果RL策略的关节顺序与机器人不同，修改 `policy_order` 并确保 `generate_permutation` 正确映射。

### 5.3 关节索引到EtherCAT从站映射

**文件位置**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:132-138`

```cpp
// 从站编号 = 关节索引 + 1
// 关节顺序：FL_HipX(0→从站1), FL_HipY(1→从站?), FL_Knee(2→从站2), 
//           FR_HipX(3→从站?), FR_HipY(4→从站?), FR_Knee(5→从站11),
//           HL_HipX(6→从站6), HL_HipY(7→从站?), HL_Knee(8→从站8),
//           HR_HipX(9→从站9), HR_HipY(10→从站?), HR_Knee(11→从站?)
```

**注意**: 当前代码假设 `slave_num = joint_idx + 1`，但注释显示实际映射可能不同。

**如何修改**: 如果从站编号与关节索引不是简单的+1关系，需要创建映射表。

---

## 六、位置限位配置

### 6.1 限位结构

**文件位置**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:122-126`

```cpp
struct PositionLimit {
    int32_t min_limit;  // 最小限位（相对于初始位置，编码器计数）
    int32_t max_limit;  // 最大限位（相对于初始位置，编码器计数）
    bool enabled;       // 是否启用限位
};
```

### 6.2 限位配置表

**文件位置**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:149-192`

| 关节类型 | 从站编号 | 最小限位 | 最大限位 | 说明 |
|---------|---------|---------|---------|------|
| 髋关节 | 1, 6, 9, 12 | -200000 | +200000 | ±200000 counts |
| 大腿关节 | 3, 4, 10 | 0 | +800000 | 0到+800000 counts |
| 大腿关节 | 7 | -800000 | 0 | -800000到0 counts |
| 小腿关节 | 2, 8 | -600000 | 0 | -600000到0 counts |
| 小腿关节 | 5, 11 | 0 | +600000 | 0到+600000 counts |

**注意**: 限位值相对于初始位置（编码器计数），不是绝对位置。

**如何修改**: 
- 如果限位值不同，修改 `GetPositionLimit` 函数中的限位值
- 如果从站编号映射不同，修改 `slave_num` 的计算和switch语句

### 6.3 限位检查逻辑

**文件位置**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:198-222`

```cpp
// 检查位置是否达到限位，如果达到且力矩方向会继续向限位方向运动，返回true
bool CheckPositionLimitAndTorque(int joint_idx, int32_t current_pos_counts, double torque_nm) const {
    // 计算相对于初始位置的偏移
    int32_t offset = current_pos_counts - initial_positions_(joint_idx);
    
    // 达到下限：如果力矩为负（会使位置继续减小），需要置零
    if (offset <= limit.min_limit && torque_nm < 0) {
        return true;
    }
    // 达到上限：如果力矩为正（会使位置继续增大），需要置零
    if (offset >= limit.max_limit && torque_nm > 0) {
        return true;
    }
}
```

**旋转方向说明**:
- **正力矩** (`torque_nm > 0`): 使位置增大（编码器计数增加）
- **负力矩** (`torque_nm < 0`): 使位置减小（编码器计数减少）

**如何修改**: 如果旋转方向定义不同，需要修改限位检查逻辑。

---

## 七、默认位置配置

### 7.1 RL策略默认位置

**文件位置**: `rl/run_policy/Mydog_test_policy_runner_onnx.hpp:412-422`

```cpp
dof_pos_default_policy.setZero(12);
dof_pos_default_policy <<  0.0000, -0.8000, 1.2000,  // FL: HipX, HipY, Knee
                           0.0000, -0.8000, 1.2000,  // FR: HipX, HipY, Knee
                           0.0000, -0.8000, 1.2000,  // HL: HipX, HipY, Knee
                           0.0000, -0.8000, 1.2000;  // HR: HipX, HipY, Knee

dof_pos_default_robot.setZero(12);
dof_pos_default_robot <<  0.0000, -0.8000, 1.2000,  // FL: HipX, HipY, Knee
                          0.0000, -0.8000, 1.2000,  // FR: HipX, HipY, Knee
                          0.0000, -0.8000, 1.2000,  // HL: HipX, HipY, Knee
                          0.0000, -0.8000, 1.2000;  // HR: HipX, HipY, Knee
```

**单位**: 弧度 (rad)

**如何修改**: 如果默认站立姿态不同，修改这些值。

---

## 八、动作缩放配置

### 8.1 动作缩放系数

**文件位置**: `rl/run_policy/Mydog_test_policy_runner_onnx.hpp:377-380`

```cpp
std::vector<float> action_scale_robot = {
    0.125, 0.25, 0.25,  // FL: HipX, HipY, Knee
    0.125, 0.25, 0.25,  // FR: HipX, HipY, Knee
    0.125, 0.25, 0.25,  // HL: HipX, HipY, Knee
    0.125, 0.25, 0.25   // HR: HipX, HipY, Knee
};
```

**说明**: RL策略输出的动作值会乘以这些缩放系数。

**如何修改**: 如果需要调整动作幅度，修改这些缩放系数。

### 8.2 其他缩放系数

**文件位置**: `rl/run_policy/Mydog_test_policy_runner_onnx.hpp:362-363`

```cpp
float omega_scale_ = 0.25;      // 基座角速度缩放
float dof_vel_scale_ = 0.05;    // 关节速度缩放
```

**如何修改**: 如果需要调整观测值缩放，修改这些系数。

---

## 九、控制参数配置

### 9.1 PD控制参数

**文件位置**: `rl/run_policy/Mydog_test_policy_runner_onnx.hpp:424-425`

```cpp
kp_ = 30.*VecXf::Ones(12);  // 位置增益：30
kd_ = 1. *VecXf::Ones(12);  // 速度增益：1
```

**位置到力矩转换公式** (`rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:658-660`):
```cpp
τ = kp*(q_d - q) + kd*(dq_d - dq) + τ_ff
```

**如何修改**: 如果需要调整控制刚度，修改 `kp_` 和 `kd_` 值。

### 9.2 最大命令速度

**文件位置**: `rl/run_policy/Mydog_test_policy_runner_onnx.hpp:426`

```cpp
max_cmd_vel_ << 0.8, 0.8, 0.8;  // [前进, 侧移, 转向] m/s
```

**如何修改**: 如果需要调整最大速度，修改这些值。

---

## 十、EtherCAT其他配置

### 10.1 控制周期

**文件位置**: `rl/interface/robot/hardware/ethercat_motor_controller.hpp:27`

```cpp
#define CYCLE_TIME_US 500  // 控制周期：500微秒 = 0.5ms = 2kHz
```

**如何修改**: 如果需要调整控制频率，修改这个值。

### 10.2 最大力矩限制

**文件位置**: `rl/interface/robot/hardware/ethercat_motor_controller.hpp:60`

```cpp
#define MAX_TORQUE 100  // 最大力矩限制（驱动器单位）
```

**注意**: 这个值在代码中似乎未使用，实际使用的是1000（对应额定力矩）。

### 10.3 最大电机速度

**文件位置**: `rl/interface/robot/hardware/ethercat_motor_controller.hpp:61`

```cpp
#define MAX_MOTOR_SPEED 100000  // 最大电机速度（Profile Torque模式需要速度限制）
```

**如何修改**: 如果需要调整速度限制，修改这个值。

### 10.4 超时配置

**文件位置**: `rl/interface/robot/hardware/ethercat_motor_controller.hpp:26`

```cpp
#define EC_TIMEOUTMON 500  // EtherCAT超时监控（毫秒）
```

---

## 十一、旋转方向和正负定义

### 11.1 位置正负方向

**定义**:
- **正位置** (`pos_counts > 0`): 编码器计数增加的方向
- **负位置** (`pos_counts < 0`): 编码器计数减少的方向

**注意**: 具体哪个方向对应哪个物理旋转方向，取决于编码器安装方向和电机接线。

### 11.2 力矩正负方向

**定义** (`rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:210-218`):
- **正力矩** (`torque_nm > 0`): 使位置增大（编码器计数增加）
- **负力矩** (`torque_nm < 0`): 使位置减小（编码器计数减少）

**驱动器单位**:
- **正力矩**: `torque_raw > 0` (范围: 0 到 +1000)
- **负力矩**: `torque_raw < 0` (范围: -1000 到 0)

### 11.3 速度正负方向

**定义**:
- **正速度** (`vel > 0`): 位置增加的方向（rad/s）
- **负速度** (`vel < 0`): 位置减少的方向（rad/s）

**如何修改**: 如果实际硬件的旋转方向定义不同，需要：
1. 在位置读取时添加符号反转
2. 在力矩发送时添加符号反转
3. 或者在限位检查时调整逻辑

---

## 十二、初始位置处理

### 12.1 初始位置记录

**文件位置**: `rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp:374-381`

```cpp
// 如果初始位置未设置，设置为当前位置（首次读取时）
static bool initial_pos_set = false;
if (!initial_pos_set && pos_counts != 0) {
    initial_positions_(i) = pos_counts;
    if (i == count - 1) {
        initial_pos_set = true;  // 最后一个关节读取完成，标记初始位置已设置
    }
}
```

**说明**: 系统启动时，记录每个关节的初始位置（编码器计数），用于限位计算。

**如何修改**: 如果需要手动设置初始位置，修改 `initial_positions_` 的初始化。

---

## 十三、修改指南总结

### 13.1 如果编码器分辨率不同

1. 修改 `ENCODER_COUNTS_PER_REV` (`Mydog_integrated_hardware_interface.hpp:104`)
2. `POSITION_SCALE` 会自动更新

### 13.2 如果额定力矩不同

1. 修改 `RATED_TORQUE_*` 常量 (`Mydog_integrated_hardware_interface.hpp:90-101`)
2. 或修改 `GetRatedTorque` 函数中的数组 (`Mydog_integrated_hardware_interface.hpp:109-114`)

### 13.3 如果PDO映射不同

1. 修改 `MotorData` 结构体中的偏移量 (`ethercat_motor_controller.hpp:107-111`)
2. 修改 `UpdateMotorStatus` 和 `SetTargetTorquePDO` 等函数中的读写操作

### 13.4 如果关节顺序不同

1. 修改 `robot_order` 和 `policy_order` (`Mydog_test_policy_runner_onnx.hpp:365-375`)
2. 确保 `generate_permutation` 正确映射

### 13.5 如果从站编号映射不同

1. 创建从站编号到关节索引的映射表
2. 修改 `GetPositionLimit` 函数中的 `slave_num` 计算

### 13.6 如果旋转方向不同

1. 在位置读取时添加符号反转: `joint_pos_(i) = -pos_counts * POSITION_SCALE;`
2. 在力矩发送时添加符号反转: `torque_cmd = -torque_cmd;`
3. 或在限位检查时调整逻辑

### 13.7 如果限位值不同

1. 修改 `GetPositionLimit` 函数中的限位值 (`Mydog_integrated_hardware_interface.hpp:149-192`)

### 13.8 如果默认位置不同

1. 修改 `dof_pos_default_robot` 和 `dof_pos_default_policy` (`Mydog_test_policy_runner_onnx.hpp:412-422`)

### 13.9 如果动作缩放不同

1. 修改 `action_scale_robot` (`Mydog_test_policy_runner_onnx.hpp:377-380`)

### 13.10 如果控制参数不同

1. 修改 `kp_` 和 `kd_` (`Mydog_test_policy_runner_onnx.hpp:424-425`)

---

## 十四、关键文件位置索引

| 配置项 | 文件位置 | 行号 |
|--------|---------|------|
| 额定力矩 | `Mydog_integrated_hardware_interface.hpp` | 90-101 |
| 编码器分辨率 | `Mydog_integrated_hardware_interface.hpp` | 104-105 |
| 位置换算 | `Mydog_integrated_hardware_interface.hpp` | 384 |
| 力矩换算(读) | `Mydog_integrated_hardware_interface.hpp` | 387-389 |
| 力矩换算(写) | `Mydog_integrated_hardware_interface.hpp` | 436-443 |
| PDO映射 | `ethercat_motor_controller.hpp` | 308-311 |
| PDO偏移 | `ethercat_motor_controller.hpp` | 107-111 |
| 关节顺序 | `Mydog_integrated_hardware_interface.hpp` | 87-88 |
| 限位配置 | `Mydog_integrated_hardware_interface.hpp` | 149-192 |
| 默认位置 | `Mydog_test_policy_runner_onnx.hpp` | 412-422 |
| 动作缩放 | `Mydog_test_policy_runner_onnx.hpp` | 377-380 |
| 控制参数 | `Mydog_test_policy_runner_onnx.hpp` | 424-426 |

---

## 十五、注意事项

1. **编码器分辨率**: 当前使用1572840 counts/圈，但ec_sample_sea_true.c中提到131072 counts/圈，需要确认实际硬件
2. **从站映射**: 当前假设 `slave_num = joint_idx + 1`，但注释显示可能不同，需要确认
3. **旋转方向**: 正负方向定义取决于编码器安装和电机接线，需要根据实际硬件验证
4. **限位值**: 限位值相对于初始位置，不是绝对位置
5. **驱动器单位**: 力矩驱动器单位范围是±1000，对应±额定力矩

---

**文档版本**: v1.0  
**最后更新**: 2025-01-XX
