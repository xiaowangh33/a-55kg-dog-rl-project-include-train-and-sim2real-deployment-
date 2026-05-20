# 机器狗系统整合指南

**✅ 系统状态**：整合已完成，可以直接使用！

本文档说明如何将IMU、EtherCAT电机、RL控制和键盘输入整合在一起，使机器狗能够正常工作。

## 快速开始

**系统已经完整集成，只需以下步骤即可使用：**

1. **连接硬件**：
   - EtherCAT网线连接到电脑
   - IMU通过USB连接到电脑

2. **确认配置**：
   - 检查并修改 `rl/state_machine/state_machine.hpp` 中的串口和网口名称

3. **编译运行**：
   ```bash
   cd rl/build
   cmake ..
   make
   sudo ./rl_deploy
   ```

4. **键盘控制**：
   - `r`: 关节阻尼模式
   - `z`: 站立模式
   - `c`: RL控制模式
   - `w/s/a/d/q/e`: 速度控制

## 系统架构

```
键盘输入 (keyboard_interface.hpp)
    ↓
状态机 (state_machine.hpp)
    ↓
RL控制 (rl_control_state_onnx.hpp)
    ↓
硬件接口 (Mydog_integrated_hardware_interface.hpp)
    ├── IMU (hipnuc_dec.h)
    └── EtherCAT电机 (soem)
```

## 关键组件

### 1. 键盘接口 (`rl/interface/user_command/keyboard_interface.hpp`)

**功能**：从键盘获取用户指令

**控制键**：
- `r`: 切换到关节阻尼模式
- `z`: 等待站立状态时，切换到站立模式
- `c`: 站立完成后，切换到RL控制模式
- `w/s`: 前进/后退速度调节
- `a/d`: 左/右移动速度调节
- `q/e`: 左/右转向速度调节

**状态**：已修复语法错误，可以正常使用

### 2. IMU调试工具 (`rl/utils/imu_debug_tool.cpp`)

**功能**：独立测试IMU通信

**编译**：
```bash
cd rl/utils
g++ -o imu_debug_tool imu_debug_tool.cpp \
    -I../../imu/products-master/drivers \
    -I../../imu/products-master/examples/C \
    -L../../imu/products-master/examples/C/build \
    -lhipnuc_dec -lserial_port
```

**使用**（可能需要sudo权限）：
```bash
sudo ./imu_debug_tool [串口] [波特率]
# 例如：sudo ./imu_debug_tool /dev/ttyUSB0 921600
# 注意：根据实际测试，IMU使用921600波特率，不是115200！
```

**输出**：实时显示IMU的姿态角、加速度、角速度等数据

### 3. 电机调试工具 (`rl/utils/motor_debug_tool.cpp`)

**功能**：独立测试EtherCAT电机通信

**编译**：
```bash
cd rl/utils
g++ -o motor_debug_tool motor_debug_tool.cpp \
    -I../../motor/ec_sample_torque \
    -L../../motor/ec_sample_torque/build/soem_build \
    -lsoem -lm -lpthread
```

**使用**（需要root权限）：
```bash
sudo ./motor_debug_tool [网络接口]
# 例如：sudo ./motor_debug_tool enp2s0
```

**命令**：
- `status`: 显示所有电机状态
- `torque <id> <t>`: 设置电机力矩
- `enable <id>`: 使能电机
- `disable <id>`: 禁用电机
- `quit`: 退出

### 4. 整合硬件接口 (`rl/interface/robot/hardware/Mydog_integrated_hardware_interface.hpp`)

**功能**：整合IMU和EtherCAT电机，实现统一接口

**关键特性**：
1. **位置到力矩转换**：使用mujoco_simulation.py中的公式
   ```
   τ = kp*(q_d - q) + kd*(dq_d - dq) + τ_ff
   ```
   其中：
   - `kp`: 位置增益
   - `q_d`: 目标位置
   - `q`: 实际位置
   - `kd`: 速度增益
   - `dq_d`: 目标速度
   - `dq`: 实际速度
   - `τ_ff`: 前馈力矩

2. **时钟管理**：
   - 使用`std::chrono::steady_clock`确保时间戳准确
   - 时间戳单位：秒
   - 自动计算从启动开始的经过时间

3. **EtherCAT初始化**：
   - 默认等待3秒确保充分初始化
   - 初始化完成前不允许电机操作
   - 可通过`EC_INIT_WAIT_TIME`常量调整

4. **调试输出**：
   - 默认每1秒输出一次调试信息
   - 包含IMU数据、关节状态、控制命令
   - 可通过构造函数参数控制

**使用示例**：
```cpp
#include "Mydog_integrated_hardware_interface.hpp"

auto hardware = std::make_shared<MydogIntegratedHardwareInterface>(
    "Mydog",
    "/dev/ttyUSB0",  // IMU串口
    115200,          // IMU波特率
    "enp2s0",        // EtherCAT接口
    true,            // 启用调试
    1.0              // 调试输出间隔（秒）
);

hardware->Start();
// ... 使用硬件接口
hardware->Stop();
```

## 单位换算说明

### IMU数据
- **姿态角**：度 → 弧度（× π/180）
- **加速度**：m/s²（无需转换）
- **角速度**：rad/s（无需转换）

### 电机数据
- **位置**：编码器计数 → 弧度（需要根据编码器分辨率换算）
- **速度**：rpm或counts/s → rad/s（需要根据编码器分辨率换算）
- **力矩**：驱动器单位 → Nm（需要根据驱动器规格换算）

**注意**：实际换算系数需要根据硬件规格调整！

## 集成步骤

### 步骤1：测试IMU
```bash
cd rl/utils
./imu_debug_tool /dev/ttyUSB0 115200
```
确认IMU数据正常输出。

### 步骤2：测试电机
```bash
cd rl/utils
sudo ./motor_debug_tool enp2s0
```
确认电机能够正常通信和控制。

### 步骤3：修改状态机使用整合接口

在`rl/state_machine/state_machine.hpp`中，将硬件接口替换为整合接口：

```cpp
// 原来的代码
// ri_ptr_ = std::make_shared<MydogHardwareInterface>(...);

// 改为
ri_ptr_ = std::make_shared<MydogIntegratedHardwareInterface>(
    "Mydog",
    "/dev/ttyUSB0",  // 根据实际情况调整
    921600,          // 根据实际测试，IMU使用921600波特率
    "enp2s0",        // 根据实际情况调整
    true,            // 启用调试
    1.0              // 调试间隔
);
```

### 步骤4：编译和运行

```bash
cd rl
mkdir -p build
cd build
cmake ..
make
sudo ./rl_deploy
```

**注意**：
- 需要root权限运行（EtherCAT需要）
- EtherCAT初始化需要约3秒，请耐心等待
- 建议先进入阻尼模式（按 `r`）确认电机连接正常

## 注意事项

1. **EtherCAT初始化时间**：
   - 必须等待EtherCAT完全初始化后才能进行电机操作
   - 默认等待3秒，如果不够可以增加`EC_INIT_WAIT_TIME`

2. **时钟同步**：
   - 所有时间戳使用统一的时钟源（`std::chrono::steady_clock`）
   - 时间戳单位统一为秒

3. **调试输出**：
   - 生产环境可以关闭调试输出以提高性能
   - 调试输出频率不要太高，建议≥0.5秒

4. **权限要求**：
   - EtherCAT操作需要root权限
   - 串口访问可能需要用户组权限

5. **单位换算**：
   - 确保所有单位换算正确
   - 特别注意编码器分辨率和驱动器力矩单位

## 故障排除

### IMU无法读取数据
- 检查串口设备路径是否正确
- 检查串口权限（可能需要添加到dialout组）
- 检查波特率是否匹配

### EtherCAT初始化失败
- 检查网络接口名称是否正确
- 检查EtherCAT从站是否上电
- 检查网络连接
- 增加初始化等待时间

### 电机不响应
- 确认EtherCAT已完全初始化
- 检查电机是否已使能
- 检查力矩值是否在合理范围内
- 查看状态字确认电机状态

### 位置到力矩转换不正确
- 检查单位换算是否正确
- 检查kp、kd参数是否合理
- 检查位置和速度反馈是否正确

## 调试工具使用

### IMU调试工具
- 实时显示IMU数据
- 检查数据更新频率
- 验证数据格式和单位

### 电机调试工具
- 单独测试每个电机
- 验证EtherCAT通信
- 测试力矩控制功能

## 最终使用说明

### 系统已完成集成 ✅

系统已经完整整合了以下组件：
1. ✅ **IMU传感器**：通过串口实时读取姿态、加速度、角速度
2. ✅ **EtherCAT电机**：通过SOEM库控制12个电机，实时读取位置、速度、力矩
3. ✅ **RL控制**：通过ONNX Runtime执行强化学习策略
4. ✅ **键盘输入**：通过键盘接口接收用户命令

### 使用流程

1. **准备硬件**：
   - 确保EtherCAT网线连接正确
   - 确保IMU通过USB连接
   - 检查机器狗电源是否开启

2. **配置参数**：
   - 编辑 `rl/state_machine/state_machine.hpp`
   - 确认IMU串口路径（默认 `/dev/ttyUSB0`）
   - 确认IMU波特率（默认 `921600`）
   - 确认EtherCAT网口名称（使用 `ip addr` 查看）

3. **编译系统**：
   ```bash
   cd rl/build
   cmake ..
   make
   ```

4. **运行程序**：
   ```bash
   sudo ./rl_deploy
   ```

5. **控制机器狗**：
   - 程序启动后，等待EtherCAT初始化（约3秒）
   - 按 `r` 进入关节阻尼模式（安全模式）
   - 确认电机响应正常
   - 按 `z` 进入站立模式
   - 等待站立完成
   - 按 `c` 进入RL控制模式
   - 使用 `w/s/a/d/q/e` 控制运动

### 注意事项

1. **权限要求**：
   - 运行程序需要root权限（`sudo`）
   - IMU串口可能需要用户组权限（添加到 `dialout` 组）

2. **初始化时间**：
   - EtherCAT初始化需要约3秒
   - 初始化完成前不要进行电机操作

3. **安全操作**：
   - 建议先进入阻尼模式测试
   - 保持机器狗周围安全空间
   - 紧急情况按 `r` 切换到阻尼模式

4. **调试输出**：
   - 默认每1秒输出调试信息
   - 生产环境可以关闭（修改构造函数参数）

### 系统特性

- ✅ 实时传感器数据读取（IMU + 电机）
- ✅ 位置到力矩自动转换（PD控制）
- ✅ 位置限位保护
- ✅ 状态机安全切换
- ✅ ONNX推理引擎
- ✅ 键盘实时控制

## 参考文件

- `rl/interface/robot/simulation/mujoco_simulation.py`: 位置到力矩转换公式
- `motor/ec_sample_torque/ec_sample_sea_true.c`: EtherCAT电机控制示例
- `imu/products-master/examples/C/commands/cmd_read.c`: IMU读取示例
