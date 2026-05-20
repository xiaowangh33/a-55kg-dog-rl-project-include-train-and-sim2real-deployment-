# RL控制移动问题诊断指南

## 问题描述

在仿真环境下，RL控制能够站立，但存在以下问题：
- **无法前进或后退**：按 `w`/`s` 键没有反应
- **左右移动时摔倒**：按 `a`/`d` 键时机器人立即摔倒

---

## 可能原因及检查方法

### 1. 用户命令输入问题

#### 1.1 键盘输入是否正确传递

**检查方法**：
- 查看调试输出中的 `[用户命令]` 部分
- 按 `w` 键后，`前进速度` 应该从 0 增加到 0.1（每次按键增加 `AXIS_STEP = 0.1`）
- 按 `s` 键后，`前进速度` 应该减少

**代码位置**：
- `rl/interface/user_command/keyboard_interface.hpp`：键盘输入处理
- `rl/state_machine/rl_control_state_onnx.hpp`：命令读取和调试输出

**可能问题**：
- 键盘输入线程未启动
- 命令被重置（300ms后自动归零）

#### 1.2 命令自动归零机制

**代码位置**：`rl/interface/user_command/keyboard_interface.hpp` 第155-157行

```cpp
if(current_time - forward_time_record > 300.) usr_cmd_.forward_vel_scale = 0;
if(current_time - side_time_record > 300.) usr_cmd_.side_vel_scale = 0;
if(current_time - turnning_time_record > 300.) usr_cmd_.turnning_vel_scale = 0;
```

**说明**：如果300ms（0.3秒）内没有按键，命令会自动归零。这意味着需要持续按键才能保持命令。

**解决方案**：
- 如果需要持续移动，需要持续按键或修改自动归零时间
- 或者修改为按键后保持命令，直到按下相反方向键

---

### 2. 命令缩放问题

#### 2.1 max_cmd_vel_ 配置

**代码位置**：`rl/run_policy/Mydog_test_policy_runner_onnx.hpp` 第431行

```cpp
max_cmd_vel_ << 0.8, 0.8, 0.8;  // 前进、侧移、转向的最大速度
```

**说明**：
- `cmd_vel_normlized` 的范围是 [-1, 1]（归一化命令）
- 实际传递给策略的速度 = `cmd_vel_normlized * max_cmd_vel_`
- 例如：`forward_vel_scale = 0.5` → 实际速度 = `0.5 * 0.8 = 0.4 m/s`

**可能问题**：
- `max_cmd_vel_` 可能太小，导致策略无法响应
- 或者策略训练时使用的速度范围与当前配置不一致

**检查方法**：
- 查看调试输出中的 `[用户命令]` 部分，确认命令值
- 查看策略观察值中的 `cmd_vel` 部分，确认实际传递给策略的速度

**解决方案**：
- 如果策略训练时使用的速度范围更大，可以增加 `max_cmd_vel_`
- 例如：`max_cmd_vel_ << 1.0, 1.0, 1.0;` 或更大

---

### 3. 策略响应问题

#### 3.1 策略是否正确处理命令

**检查方法**：
- 查看调试输出中的策略输出
- 当有前进命令时，策略应该调整关节位置以实现前进动作
- 特别是HipX和Knee关节应该有明显变化

**可能问题**：
- 策略训练时使用的命令格式与当前不一致
- 策略观察空间中的命令位置不正确
- 策略没有学习到移动行为

#### 3.2 策略观察空间

**代码位置**：`rl/run_policy/Mydog_test_policy_runner_onnx.hpp` 第526-532行

```cpp
current_obs_ << base_omgea,        // 3维：角速度
                projected_gravity, // 3维：投影重力
                cmd_vel,           // 3维：速度命令（已缩放）
                joint_pos_rl,      // 12维：关节位置（策略坐标系）
                joint_vel_rl,      // 12维：关节速度
                last_action;       // 12维：上一次动作
```

**说明**：命令在第9-11个位置（索引8-10）

**检查方法**：
- 确认 `cmd_vel` 的值是否正确
- 确认策略训练时观察空间的格式是否一致

---

### 4. 控制参数问题

#### 4.1 Kp/Kd 参数

**代码位置**：`rl/run_policy/Mydog_test_policy_runner_onnx.hpp` 第429行

```cpp
kp_ = 30.*VecXf::Ones(12);  // 位置增益
kd_ = 1. *VecXf::Ones(12);  // 速度增益
```

**可能问题**：
- Kp/Kd 可能不合适，导致响应太慢或太快
- 移动时需要更大的Kp来快速响应位置变化
- 或者需要更大的Kd来抑制振荡

**检查方法**：
- 查看调试输出中的位置误差
- 如果误差很大但力矩很小，可能需要增加Kp
- 如果振荡严重，可能需要增加Kd

**解决方案**：
- 尝试增加Kp：`kp_ = 50.*VecXf::Ones(12);` 或更大
- 尝试增加Kd：`kd_ = 2. *VecXf::Ones(12);` 或更大

---

### 5. 仿真环境问题

#### 5.1 摩擦力参数

**可能问题**：
- 地面摩擦力太小，导致打滑
- 地面摩擦力太大，导致无法移动
- 关节摩擦力不合适

**检查方法**：
- 查看PyBullet仿真中的摩擦力设置
- 查看URDF中的摩擦系数

**解决方案**：
- 调整地面摩擦系数（通常在URDF或仿真初始化中设置）
- 调整关节阻尼（在URDF中设置）

#### 5.2 接触参数

**可能问题**：
- 接触刚度不合适
- 接触阻尼不合适

**检查方法**：
- 查看PyBullet仿真中的接触参数设置

---

### 6. 坐标系问题

#### 6.1 前进/后退方向

**可能问题**：
- 前进方向定义错误
- 策略训练时的坐标系与当前不一致

**检查方法**：
- 查看策略输出，确认前进命令时哪些关节在变化
- 确认关节变化方向是否正确

#### 6.2 左右移动方向

**可能问题**：
- 侧移方向定义错误
- 侧移时重心调整不当，导致摔倒

**检查方法**：
- 查看策略输出，确认侧移命令时哪些关节在变化
- 确认侧移时是否有适当的重心调整

---

### 7. 平滑过渡问题

#### 7.1 从站立到移动的过渡

**代码位置**：`rl/state_machine/rl_control_state_onnx.hpp` 第320-333行

**可能问题**：
- 平滑过渡时间太长（50步 = 0.05秒）
- 过渡期间命令被忽略

**检查方法**：
- 查看平滑过渡的调试输出
- 确认过渡完成后命令是否生效

---

## 诊断步骤

### 步骤1：检查命令输入

1. 进入RL控制模式
2. 按 `w` 键，查看调试输出中的 `[用户命令]` 部分
3. 确认 `前进速度` 是否从 0 增加到 0.1
4. 持续按 `w` 键，确认速度是否持续增加（最大到1.0）

**如果命令没有变化**：
- 检查键盘输入线程是否启动
- 检查是否在RL控制模式下（`msfb_.current_state == RobotMotionState::RLControlMode`）

### 步骤2：检查命令传递

1. 查看调试输出中的策略观察值
2. 确认 `cmd_vel` 的值是否正确（应该是 `cmd_vel_normlized * max_cmd_vel_`）

**如果命令值不正确**：
- 检查 `max_cmd_vel_` 配置
- 检查命令缩放逻辑

### 步骤3：检查策略响应

1. 查看调试输出中的策略输出
2. 当有前进命令时，查看关节位置是否有变化
3. 特别关注HipX和Knee关节

**如果策略没有响应**：
- 检查策略观察空间格式
- 检查策略是否正确加载
- 可能需要重新训练策略

### 步骤4：检查控制参数

1. 查看调试输出中的位置误差
2. 查看调试输出中的力矩值
3. 如果误差大但力矩小，可能需要增加Kp
4. 如果振荡严重，可能需要增加Kd

### 步骤5：检查仿真环境

1. 检查地面摩擦力设置
2. 检查关节阻尼设置
3. 尝试调整这些参数

---

## 快速修复建议

### 修复1：增加命令保持时间

**文件**：`rl/interface/user_command/keyboard_interface.hpp`

**修改**：将自动归零时间从300ms增加到更长时间（例如3000ms）

```cpp
if(current_time - forward_time_record > 3000.) usr_cmd_.forward_vel_scale = 0;
if(current_time - side_time_record > 3000.) usr_cmd_.side_vel_scale = 0;
if(current_time - turnning_time_record > 3000.) usr_cmd_.turnning_vel_scale = 0;
```

### 修复2：增加max_cmd_vel_

**文件**：`rl/run_policy/Mydog_test_policy_runner_onnx.hpp`

**修改**：增加最大速度

```cpp
max_cmd_vel_ << 1.0, 1.0, 1.0;  // 从0.8增加到1.0
```

### 修复3：增加控制增益

**文件**：`rl/run_policy/Mydog_test_policy_runner_onnx.hpp`

**修改**：增加Kp和Kd

```cpp
kp_ = 50.*VecXf::Ones(12);  // 从30增加到50
kd_ = 2. *VecXf::Ones(12);  // 从1增加到2
```

### 修复4：添加命令平滑

**文件**：`rl/state_machine/rl_control_state_onnx.hpp`

**修改**：取消注释命令平滑代码（第62-73行）

```cpp
static Vec3f cmd_vel;
Vec3f cmd_vel_input = Vec3f(uc_ptr_->GetUserCommand().forward_vel_scale, 
                            uc_ptr_->GetUserCommand().side_vel_scale, 
                            uc_ptr_->GetUserCommand().turnning_vel_scale);

Eigen::Vector3f vel_delta = cmd_vel_input - cmd_vel;
const Eigen::Vector3f vel_delta_const(0.0015, 0.001, 0.0012);
for(int i=0;i<3;++i){
    if(fabs(vel_delta(i)) > vel_delta_const(i)) vel_delta(i) = Sign(vel_delta(i))*vel_delta_const(i);
}
cmd_vel+=vel_delta;           
rbs_.cmd_vel_normlized = cmd_vel;
```

这样可以平滑命令变化，避免突然的命令跳跃导致摔倒。

---

## 调试输出说明

### 用户命令输出

```
[用户命令]
  前进速度: 0.5000
  侧移速度: 0.0000
  转向速度: 0.0000
```

**说明**：
- `前进速度`：归一化命令值，范围 [-1, 1]
- 实际速度 = `前进速度 * max_cmd_vel_[0]` = `0.5 * 0.8 = 0.4 m/s`

### 策略输出

查看策略输出的关节位置，特别是：
- **HipX关节**：前进时应该有变化
- **HipY关节**：侧移时应该有变化
- **Knee关节**：移动时应该有变化

---

## 常见问题FAQ

### Q1: 按w键没有反应

**可能原因**：
1. 键盘输入线程未启动
2. 不在RL控制模式下
3. 命令被自动归零

**解决方法**：
1. 检查是否在RL控制模式下（按 `c` 键进入）
2. 持续按 `w` 键，不要松开
3. 查看调试输出确认命令值

### Q2: 前进时机器人不动

**可能原因**：
1. 命令值太小
2. 策略没有响应
3. 控制参数不合适

**解决方法**：
1. 增加 `max_cmd_vel_`
2. 增加Kp值
3. 检查策略输出

### Q3: 左右移动时摔倒

**可能原因**：
1. 侧移时重心调整不当
2. 控制参数不合适
3. 策略没有学习到侧移行为

**解决方法**：
1. 启用命令平滑（见修复4）
2. 增加Kd值以增加稳定性
3. 检查策略训练数据是否包含侧移行为

---

## 总结

移动问题的诊断需要系统性地检查：
1. **命令输入**：确认键盘输入是否正确传递
2. **命令处理**：确认命令缩放和格式是否正确
3. **策略响应**：确认策略是否正确处理命令
4. **控制参数**：确认Kp/Kd是否合适
5. **仿真环境**：确认摩擦力等参数是否合适

建议按照诊断步骤逐一检查，并根据实际情况调整参数。
