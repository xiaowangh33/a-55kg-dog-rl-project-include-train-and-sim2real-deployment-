# 整合使用示例

本文档展示如何在状态机中使用整合的硬件接口。

## 修改state_machine.hpp

在`rl/state_machine/state_machine.hpp`的构造函数中，找到硬件接口初始化部分：

```cpp
// 原来的代码（约第125行）
if(robot_type == RobotType::Mydog)
{
    // 原来的硬件接口
    // ri_ptr_ = std::make_shared<MydogHardwareInterface>(...);
    
    // 改为使用整合硬件接口
    ri_ptr_ = std::make_shared<MydogIntegratedHardwareInterface>(
        "Mydog",
        "/dev/ttyUSB0",  // IMU串口，根据实际情况调整
        115200,          // IMU波特率
        "enp2s0",        // EtherCAT网络接口，根据实际情况调整
        true,            // 启用调试输出
        1.0              // 调试输出间隔（秒）
    );
}
```

## 完整修改示例

```cpp
// 在state_machine.hpp文件开头添加头文件
#include "robot/hardware/Mydog_integrated_hardware_interface.hpp"

// 在StateMachine构造函数中（约第125行）
if(robot_type == RobotType::Mydog)
{
    // 使用整合硬件接口
    ri_ptr_ = std::make_shared<MydogIntegratedHardwareInterface>(
        "Mydog",
        "/dev/ttyUSB0",  // IMU串口
        921600,          // IMU波特率（根据实际测试，使用921600）  
        "enp2s0",        // EtherCAT接口
        true,            // 调试模式
        1.0              // 调试间隔
    );
    
    // 其他初始化代码保持不变
    // ...
}
```

## 运行流程

1. **启动程序**：
   ```bash
   cd rl/build
   sudo ./rl_deploy
   ```

2. **初始化过程**：
   - IMU线程启动，打开串口
   - EtherCAT线程启动，初始化网络
   - 等待3秒确保EtherCAT完全初始化
   - 开始控制循环

3. **键盘控制**：
   - 程序启动后进入`Idle`状态
   - 按`z`键：切换到`StandingUp`状态
   - 按`c`键：切换到`RLControlMode`状态
   - 在RL控制模式下：
     - `w/s`: 前进/后退
     - `a/d`: 左/右移动
     - `q/e`: 左/右转向
   - 按`r`键：切换到`JointDamping`状态（安全模式）

## 调试输出示例

整合硬件接口会定期输出调试信息：

```
========== 硬件接口调试信息 ==========
时间戳: 5.234 秒

[IMU数据]
  RPY (度): 0.123, -0.456, 1.789
  加速度 (m/s²): 0.12, -0.34, 9.81
  角速度 (rad/s): 0.001, -0.002, 0.003

[关节状态]
  位置 (rad): 0.123 -0.456 0.789 -0.123 0.456 -0.789
  速度 (rad/s): 0.001 -0.002 0.003 -0.001 0.002 -0.003
  力矩 (Nm): 0.1 -0.2 0.3 -0.1 0.2 -0.3

[控制命令]
  目标位置 (rad): 0.100 -0.400 0.700 -0.100 0.400 -0.700
  计算力矩 (Nm): 0.15 -0.25 0.35 -0.15 0.25 -0.35
=====================================
```

## 注意事项

1. **串口权限**：确保当前用户有权限访问IMU串口
   ```bash
   sudo chmod 666 /dev/ttyUSB0
   # 或添加用户到dialout组
   sudo usermod -a -G dialout $USER
   ```

2. **网络接口**：确认EtherCAT网络接口名称
   ```bash
   ip link show
   # 查找EtherCAT接口，通常是enp2s0, eth0等
   ```

3. **root权限**：EtherCAT操作需要root权限
   ```bash
   sudo ./rl_deploy
   ```

4. **初始化时间**：如果EtherCAT初始化失败，可以增加等待时间
   - 修改`Mydog_integrated_hardware_interface.hpp`中的`EC_INIT_WAIT_TIME`常量

## 故障排查

### 问题1：IMU无法读取
- 检查串口路径是否正确
- 检查串口权限
- 使用`imu_debug_tool`单独测试

### 问题2：电机无响应
- 检查EtherCAT接口名称
- 检查从站是否上电
- 使用`motor_debug_tool`单独测试
- 确认EtherCAT已完全初始化

### 问题3：控制不稳定
- 检查单位换算是否正确
- 检查kp、kd参数是否合理
- 检查控制频率是否足够高（建议≥1kHz）

## 性能优化

1. **关闭调试输出**：生产环境可以关闭
   ```cpp
   ri_ptr_ = std::make_shared<MydogIntegratedHardwareInterface>(
       "Mydog", "/dev/ttyUSB0", 115200, "enp2s0",
       false,  // 关闭调试
       0.0     // 调试间隔设为0
   );
   ```

2. **调整控制频率**：根据实际需求调整EtherCAT控制循环频率

3. **优化数据读取**：减少不必要的内存拷贝
