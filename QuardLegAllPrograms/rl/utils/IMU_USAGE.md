# IMU调试工具使用说明

## ✅ 测试结果

使用原始hihost工具测试成功：
```bash
cd /home/gu/r_m_k_i_v1.2/imu/products-master/examples/C
sudo ./build/hihost -p /dev/ttyUSB0 -b 921600 read
```

## 重要发现

1. **波特率**: 必须使用 **921600**，不是115200！
2. **权限**: 可能需要sudo权限
3. **串口**: `/dev/ttyUSB0`

## 使用编译好的调试工具

```bash
cd /home/gu/r_m_k_i_v1.2/rl/utils
sudo ./imu_debug_tool /dev/ttyUSB0 921600
```

## 工具功能

- 实时显示IMU数据：
  - 姿态角（Roll, Pitch, Yaw）
  - 加速度（X, Y, Z）
  - 角速度（X, Y, Z）
  - 磁力计数据
  - 四元数
  - 温度、气压等

- 显示更新频率：每50ms更新一次
- 帧率统计：每秒显示一次数据接收帧率

## 退出

按 `Ctrl+C` 退出程序

## 故障排查

如果无法读取数据：
1. 检查串口权限：`ls -l /dev/ttyUSB0`
2. 确认波特率是921600
3. 尝试使用sudo运行
4. 检查IMU是否已正确连接
