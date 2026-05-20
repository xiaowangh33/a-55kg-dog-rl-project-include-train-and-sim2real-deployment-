# 电机调试工具修复说明

## 问题描述

运行 `sudo ./motor_debug_tool enp59s0` 时出现：
```
[步骤4] 切换到OPERATIONAL状态...
[错误] 无法进入OPERATIONAL状态
```

## 问题原因

原始实现直接尝试切换到OPERATIONAL状态，缺少必要的中间步骤：
1. 没有先切换到SAFE_OP状态
2. 没有在SAFE_OP状态下预热PDO通信
3. 没有正确处理从站状态恢复

## 修复方案

参考 `ec_sample_sea_true.c` 的完整实现，添加了以下步骤：

### 1. 切换到SAFE_OP状态
```cpp
// 先让所有从站进入SAFE_OP
for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
    ctx.slavelist[i].state = EC_STATE_SAFE_OP;
    ecx_writestate(&ctx, i);
}
ctx.slavelist[0].state = EC_STATE_SAFE_OP;
ecx_writestate(&ctx, 0);
ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
```

### 2. PDO预热（关键步骤！）
在SAFE_OP状态下发送100个周期的PDO数据，让从站"热身"并验证数据格式：
```cpp
for (int i = 0; i < 100; i++) {
    ecx_send_processdata(&ctx);
    int wkc_test = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
    // ... 验证WKC
    usleep(10000);  // 10ms间隔
}
```

### 3. 切换到OPERATIONAL状态
```cpp
ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
ecx_writestate(&ctx, 0);
// 等待状态转换...
```

### 4. 从站状态检查和恢复
- 检查每个从站的状态
- 如果从站在SAFE_OP，尝试切换到OPERATIONAL
- 如果从站有错误，尝试重新配置
- 最多重试5次

## 修复后的初始化流程

1. **步骤1**: 初始化EtherCAT网络接口
2. **步骤2**: 扫描从站
3. **步骤3**: 配置PDO
4. **步骤4**: 切换到SAFE_OP状态
5. **步骤5**: 预热PDO通信（100个周期，约1秒）
6. **步骤6**: 切换到OPERATIONAL状态
7. **步骤7**: 检查从站状态并尝试恢复（最多重试5次）

## 使用建议

1. **确保网络接口正确**：使用 `ip link show` 查看EtherCAT接口
2. **确保从站已上电**：所有12个电机必须已上电
3. **等待初始化完成**：初始化过程可能需要几秒钟
4. **查看详细输出**：如果仍有问题，查看从站状态码和错误信息

## 测试

重新编译并测试：
```bash
cd /home/gu/r_m_k_i_v1.2/rl/utils
./build_motor_debug.sh
sudo ./motor_debug_tool enp59s0
```

如果仍有问题，查看输出的详细错误信息，特别是：
- 从站状态码（ALstatuscode）
- 从站状态（state）
- WKC值是否达到期望值
