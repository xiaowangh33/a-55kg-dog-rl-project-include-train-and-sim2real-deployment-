# EtherCAT电机调试工具使用说明

## ✅ 编译状态

电机调试工具已成功编译！

## 编译方法

```bash
cd /home/gu/r_m_k_i_v1.2/rl/utils
./build_motor_debug.sh
```

或者手动编译：
```bash
cd /home/gu/r_m_k_i_v1.2/rl/utils
g++ -o motor_debug_tool_with_limit motor_debug_tool_with_limit.cpp \
    -I../../motor/ec_sample_torque/build/soem_build/include \
    -I../../motor/ec_sample_torque/SOEM/SOEM/include \
    -I../../motor/ec_sample_torque/SOEM/SOEM/osal \
    -I../../motor/ec_sample_torque/SOEM/SOEM/osal/linux \
    -I../../motor/ec_sample_torque/SOEM/SOEM/oshw/linux \
    -I../../motor/ec_sample_torque \
    ../../motor/ec_sample_torque/build/soem_build/libsoem.a \
    -lm -lpthread -std=c++11 -Wall -Wextra
```

## 使用方法

### 基本使用

```bash
cd /home/gu/r_m_k_i_v1.2/rl/utils
sudo ./motor_debug_tool_with_limit [网络接口]
```

例如：
```bash
sudo ./motor_debug_tool_with_limit enp2s0
```

### 功能说明

1. **初始化**：
   - 自动初始化EtherCAT网络
   - 扫描并配置从站
   - 配置PDO映射
   - 使能所有电机

2. **命令**：
   - `status` 或 `s`: 显示所有电机状态
   - `torque <id> <t>`: 设置指定电机的目标力矩
     - `id`: 电机ID（1-12）
     - `t`: 力矩值（单位：驱动器单位）
   - `torqueall <t>`: 所有电机设置相同力矩
   - `help` 或 `h`: 显示帮助信息
   - `quit` 或 `q`: 退出程序

### 状态信息

工具会显示每个电机的：
- 目标力矩
- 实际力矩
- 实际位置
- 状态字（16进制）
- 模式显示值（期望=4，Profile Torque模式）
- CiA-402状态机状态

### 注意事项

1. **权限**：必须使用sudo运行（EtherCAT需要root权限）
2. **初始化时间**：默认等待3秒确保充分初始化
3. **网络接口**：确认EtherCAT网络接口名称（通常是enp2s0, eth0等）
4. **从站数量**：最多支持12个电机
5. **安全**：退出程序时会自动禁用所有电机

## 故障排查

### 问题1：无法初始化EtherCAT
- 检查网络接口名称是否正确
- 使用 `ip link show` 查看可用接口
- 确认EtherCAT从站已上电

### 问题2：未找到从站
- 检查EtherCAT网络连接
- 确认所有从站已上电
- 检查网络接口是否正确

### 问题3：电机无法使能
- 查看状态字确认电机状态
- 检查是否有故障（状态字bit3=1）
- 确认模式是否正确设置为4（Profile Torque）

### 问题4：电机不响应力矩命令
- 确认电机已进入OPERATION_ENABLED状态
- 检查目标力矩值是否在合理范围内
- 查看实际力矩反馈是否变化

## 技术细节

### PDO配置
- **RxPdo (0x1605)**: 16字节，包含目标位置、目标速度、目标力矩、控制字、模式等
- **TxPdo (0x1A02)**: 10字节，包含实际位置、实际力矩、状态字、模式显示等

### 控制模式
- 使用 **Profile Torque Mode (模式4)** 进行力矩控制
- 通过PDO直接设置目标力矩
- 驱动器内部处理速度限制

### 控制周期
- 默认控制周期：500us (2kHz)
- 实时控制循环在独立线程中运行

## 下一步

1. 测试电机通信：运行工具并检查是否能读取电机状态
2. 测试力矩控制：使用`torque`命令设置力矩，观察电机响应
3. 整合到系统：在整合硬件接口中使用相同的EtherCAT控制逻辑
