# ec_sample_sea_true - 四足机器狗电机力矩控制程序

## 简介

这是一个基于 SOEM (Simple Open EtherCAT Master) 的 SEA 驱动器多电机力矩控制示例程序。程序使用 Profile Torque Mode (模式4) 控制最多 12 个电机，每个电机可以独立设置目标力矩。

## 功能特性

- **多电机力矩控制**: 支持同时控制最多 12 个电机（从站 1-12）
- **Profile Torque Mode**: 使用 CiA-402 Profile Torque Mode (模式4) 进行力矩控制
- **独立控制**: 每个电机可以独立设置目标力矩
- **实时反馈**: 实时读取和显示所有电机的实际力矩、位置、状态等信息
- **交互式命令**: 支持通过终端输入命令控制电机

## 系统要求

- Linux 系统（推荐 Ubuntu 18.04 或更高版本）
- CMake 3.22 或更高版本
- GCC 编译器
- SOEM 库源码（位于 `../SOEM/SOEM` 或已安装）
- Root 权限（运行程序时需要）

## 编译步骤

### 1. 确保 SOEM 库可用

程序需要 SOEM 库。有两种方式：

**方式 A: 使用相对路径的 SOEM 源码（推荐）**

确保 SOEM 源码位于：
```
../SOEM/SOEM/
```

**方式 B: 指定 SOEM 路径**

如果 SOEM 在其他位置，可以通过 CMake 变量指定：
```bash
cmake -DSOEM_ROOT=/path/to/SOEM/SOEM ..
```

**方式 C: 使用已安装的 SOEM**

如果 SOEM 已经通过 CMake 安装到系统，CMake 会自动找到。

### 2. 创建构建目录

```bash
cd ec_sample_torque
mkdir -p build
cd build
```

### 3. 配置项目

```bash
cmake ..
```

如果需要指定 SOEM 路径：
```bash
cmake -DSOEM_ROOT=/path/to/SOEM/SOEM ..
```

### 4. 编译

```bash
make
```

或者使用并行编译（更快）：
```bash
make -j$(nproc)
```

### 5. 编译输出

编译完成后，可执行文件位于：
```
build/ec_sample_sea_true
```

## 运行程序

### 基本用法

程序需要 root 权限运行，并且需要指定网络接口名称：

```bash
sudo ./build/ec_sample_sea_true <网络接口名>
```

例如：
```bash
sudo ./build/ec_sample_sea_true enp2s0
```

### 查找网络接口

可以使用以下命令查找 EtherCAT 网络接口：

```bash
ip link show
```

或者：

```bash
ifconfig
```

常见的接口名称格式：`eth0`, `enp2s0`, `enp3s0` 等。

## 命令说明

程序运行后，可以通过终端输入以下命令：

### 基本命令

- `torque <motor_id> <torque>` - 设置指定电机的目标力矩
  - `motor_id`: 电机编号（1-12）
  - `torque`: 目标力矩值（单位：编码器计数，通常为千分之一额定力矩）
  - 示例: `torque 1 1000`

- `torqueall <torque>` - 同时设置所有电机的目标力矩
  - 示例: `torqueall 0`

- `status` - 显示当前所有电机的详细状态
  - 包括：实际力矩、实际位置、状态字、模式等

- `help` - 显示帮助信息

- `quit` 或 `exit` - 退出程序

### 命令示例

```
torque 1 1000       # 设置电机 1 的目标力矩为 1000
torque 2 -500       # 设置电机 2 的目标力矩为 -500（反向）
torqueall 0         # 所有电机力矩归零
status              # 查看所有电机状态
quit                # 退出程序
```

## PDO 映射配置

程序使用以下 PDO 映射（根据 SEA.xml ESI 文件）：

### TxPdo (输入，从站→主站)
- **索引**: 0x1A02
- **SM**: SM3
- **长度**: 10 字节
- **映射内容**:
  - Position actual value (0x6064:0) @ offset 0 (4 bytes)
  - Torque actual value (0x6077:0) @ offset 4 (2 bytes)
  - Status word (0x6041:0) @ offset 6 (2 bytes)
  - Mode of operation display (0x6061:0) @ offset 8 (1 byte)

### RxPdo (输出，主站→从站)
- **索引**: 0x1605 (Fixed="1")
- **SM**: SM2
- **长度**: 16 字节
- **映射内容**:
  - Target Position (0x607A:0) @ offset 0 (4 bytes)
  - Target Velocity (0x60FF:0) @ offset 4 (4 bytes)
  - Target Torque (0x6071:0) @ offset 8 (2 bytes) - **关键：用于力矩控制**
  - Max. Torque (0x6072:0) @ offset 10 (2 bytes)
  - Control word (0x6040:0) @ offset 12 (2 bytes)
  - Mode of operation (0x6060:0) @ offset 14 (1 byte) - **关键：设置为模式4**
  - Padding @ offset 15 (1 byte)

## 控制模式

程序使用 **Profile Torque Mode (模式4)** 进行力矩控制：

- **模式代码**: 4 (MODE_PROFILE_TORQUE)
- **特点**: 
  - 通过 PDO 直接设置目标力矩
  - 驱动器内部处理速度限制
  - 适用于需要精确力矩控制的场景

## 故障排除

### 编译错误

**错误: 未找到 SOEM 库**

解决方案：
1. 确保 SOEM 源码在 `../SOEM/SOEM/` 目录
2. 或使用 `-DSOEM_ROOT=<path>` 指定路径
3. 或先编译安装 SOEM 库

**错误: 找不到 soem_utlity.h**

解决方案：
- 确保 `soem_utlity.h` 文件在 `ec_sample_torque` 目录中

### 运行错误

**错误: Permission denied**

解决方案：
- 使用 `sudo` 运行程序

**错误: No such device**

解决方案：
- 检查网络接口名称是否正确
- 使用 `ip link show` 查看可用接口

**错误: 无法连接到 EtherCAT 从站**

解决方案：
1. 检查 EtherCAT 网络连接
2. 确保所有从站已上电
3. 检查网络接口是否正确
4. 查看程序输出的错误信息

**错误: 电机不响应力矩命令**

解决方案：
1. 检查电机是否已进入 Operation Enabled 状态
2. 确认 Mode of Operation 已正确设置为 4 (Profile Torque)
3. 检查目标力矩值是否在合理范围内
4. 查看状态字确认电机状态

## 文件结构

```
ec_sample_torque/
├── CMakeLists.txt          # CMake 构建配置
├── README.md               # 本文件
├── ec_sample_sea_true.c    # 主程序源码
└── soem_utlity.h          # SOEM 工具函数头文件
```

## 注意事项

1. **力矩单位**: 力矩值的单位取决于驱动器配置，通常是千分之一额定力矩。请参考驱动器文档确认具体单位。

2. **速度限制**: Profile Torque 模式下，驱动器会根据内部速度限制参数限制电机速度。如需调整，请通过 SDO 配置相关参数。

3. **安全**: 力矩控制模式下，电机可能会产生较大力矩，请确保安全措施到位。

4. **状态检查**: 在设置力矩前，确保电机已进入 Operation Enabled 状态。

## 许可证

本程序基于 SOEM 库开发。SOEM 采用 GPLv3 和商业双重许可。

## 技术支持

如有问题，请检查：
1. SOEM 库是否正确编译
2. 网络接口配置是否正确
3. EtherCAT 从站连接是否正常
4. 程序输出的错误和警告信息
5. 电机状态字和模式是否正确

## 版本信息

- 程序版本: 基于 ec_sample_sea_true.c
- SOEM 版本: 2.0.0
- 最后更新: 2024
