# ec_sample.c 代码分析与思路梳理

## 一、程序概述

`ec_sample.c` 是 SOEM (Simple Open EtherCAT Master) 库的基础示例程序，演示了如何：
- 初始化 EtherCAT 主站
- 扫描和配置从站
- 映射 PDO (Process Data Object)
- 实现实时周期性数据交换
- 处理从站错误和恢复
- 使用分布式时钟同步

## 二、代码结构

### 2.1 全局变量

```c
static uint8 IOmap[4096];              // PDO 数据映射缓冲区
static OSAL_THREAD_HANDLE threadrt, thread1;  // 两个线程句柄
static int expectedWKC;                 // 期望的工作计数器值
static int wkc;                         // 实际工作计数器值
static int mappingdone, dorun, inOP, dowkccheck;  // 状态标志
static int currentgroup = 0;            // 当前组索引
static int cycle = 0;                   // 循环计数
static int64_t cycletime = 1000000;     // 循环周期（默认1ms）
static ecx_contextt ctx;                // EtherCAT 上下文
```

**关键变量说明：**
- `IOmap`: 存储所有从站的输入输出数据
- `expectedWKC`: 期望的工作计数器，用于验证数据交换是否成功
- `wkc`: 实际工作计数器，每次数据交换后更新
- `dorun`: 控制实时循环是否运行
- `inOP`: 表示网络是否处于 OPERATIONAL 状态

### 2.2 时间同步函数

#### `add_time_ns()` - 时间加法
```c
void add_time_ns(ec_timet *ts, int64 addtime)
```
- 功能：将纳秒时间加到时间戳上
- 用途：计算下一个循环周期的开始时间

#### `ec_sync()` - PI 控制器同步
```c
void ec_sync(int64 reftime, int64 cycletime, int64 *offsettime)
```
- 功能：使用 PI 控制器同步 Linux 系统时间与分布式时钟
- 参数：
  - `reftime`: 参考时间（DC 时间）
  - `cycletime`: 循环周期
  - `offsettime`: 输出的时间偏移量
- 原理：通过 PI 控制算法计算时间偏移，使 Linux 时间与 DC 时间同步

## 三、核心线程

### 3.1 实时循环线程 (`ecatthread`)

**功能：** 执行周期性的 EtherCAT 数据交换

**执行流程：**
1. **等待映射完成**
   ```c
   while (!mappingdone) {
       osal_usleep(100);
   }
   ```

2. **初始化时间戳**
   - 获取当前单调时间
   - 四舍五入到最近的毫秒

3. **发送初始数据**
   ```c
   ecx_send_processdata(&ctx);
   ```

4. **主循环**（周期性执行）
   ```c
   while (1) {
       // 1. 计算下一个循环开始时间
       add_time_ns(&ts, cycletime + toff);
       
       // 2. 等待到循环开始时间
       osal_monotonic_sleep(&ts);
       
       // 3. 如果允许运行
       if (dorun > 0) {
           cycle++;
           
           // 4. 接收过程数据
           wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
           
           // 5. 检查工作计数器
           if (wkc != expectedWKC)
               dowkccheck++;
           else
               dowkccheck = 0;
           
           // 6. 如果有分布式时钟，进行时间同步
           if (ctx.slavelist[0].hasdc && (wkc > 0)) {
               ec_sync(ctx.DCtime, cycletime, &toff);
           }
           
           // 7. 处理邮箱消息
           ecx_mbxhandler(&ctx, 0, 4);
           
           // 8. 发送过程数据
           ecx_send_processdata(&ctx);
       }
   }
   ```

**关键点：**
- 使用单调时间确保周期性准确
- 通过 PI 控制器实现时间同步
- 工作计数器用于验证数据交换成功

### 3.2 从站错误检查线程 (`ecatcheck`)

**功能：** 监控从站状态，处理错误和恢复

**执行流程：**
```c
while (1) {
    if (inOP && ((dowkccheck > 2) || ctx.grouplist[currentgroup].docheckstate)) {
        // 1. 读取所有从站状态
        ecx_readstate(&ctx);
        
        // 2. 遍历所有从站
        for (slaveix = 1; slaveix <= ctx.slavecount; slaveix++) {
            ec_slavet *slave = &ctx.slavelist[slaveix];
            
            // 3. 检查从站状态
            if (slave->state != EC_STATE_OPERATIONAL) {
                // 处理不同错误情况
            }
        }
    }
    osal_usleep(10000);  // 每10ms检查一次
}
```

**错误处理策略：**

1. **SAFE_OP + ERROR 状态**
   ```c
   if (slave->state == (EC_STATE_SAFE_OP + EC_STATE_ERROR)) {
       // 尝试确认错误
       slave->state = (EC_STATE_SAFE_OP + EC_STATE_ACK);
       ecx_writestate(&ctx, slaveix);
   }
   ```

2. **SAFE_OP 状态**
   ```c
   else if (slave->state == EC_STATE_SAFE_OP) {
       // 尝试切换到 OPERATIONAL
       slave->state = EC_STATE_OPERATIONAL;
       ecx_writestate(&ctx, slaveix);
   }
   ```

3. **其他错误状态**
   ```c
   else if (slave->state > EC_STATE_NONE) {
       // 重新配置从站
       if (ecx_reconfig_slave(&ctx, slaveix, EC_TIMEOUTMON) >= EC_STATE_PRE_OP) {
           slave->islost = FALSE;
       }
   }
   ```

4. **从站丢失**
   ```c
   else if (!slave->islost) {
       // 检查从站是否真的丢失
       if (slave->state == EC_STATE_NONE) {
           slave->islost = TRUE;
           // 清零输入数据
           memset(slave->inputs, 0x00, slave->Ibytes);
       }
   }
   ```

5. **从站恢复**
   ```c
   if (slave->islost) {
       if (slave->state <= EC_STATE_INIT) {
           // 尝试恢复从站
           if (ecx_recover_slave(&ctx, slaveix, EC_TIMEOUTMON)) {
               slave->islost = FALSE;
           }
       }
   }
   ```

## 四、网络启动流程 (`ecatbringup`)

### 4.1 初始化阶段

```c
int rv = ecx_init(&ctx, ifname);  // 初始化 EtherCAT 接口
if (rv) {
    ecx_config_init(&ctx);         // 扫描和配置从站
}
```

### 4.2 PDO 映射

```c
ecx_config_map_group(&ctx, IOmap, 0);  // 映射 PDO 到 IOmap
expectedWKC = (group->outputsWKC * 2) + group->inputsWKC;
```

**工作计数器计算：**
- `outputsWKC * 2`: 输出数据需要往返（发送+接收确认）
- `inputsWKC`: 输入数据只需接收
- 总和为期望的工作计数器值

### 4.3 分布式时钟配置

```c
mappingdone = 1;           // 标记映射完成，允许实时线程运行
ecx_configdc(&ctx);         // 配置分布式时钟
```

### 4.4 邮箱处理器配置

```c
for (int si = 1; si <= ctx.slavecount; si++) {
    ec_slavet *slave = &ctx.slavelist[si];
    if (slave->CoEdetails > 0) {
        ecx_slavembxcyclic(&ctx, si);  // 添加到循环邮箱处理器
    }
}
```

### 4.5 状态转换

**EtherCAT 状态机：**
```
INIT → PRE_OP → SAFE_OP → OPERATIONAL
  ↑                              ↓
  └─────────── (错误恢复) ────────┘
```

**代码实现：**
```c
// 1. 启动实时循环
dorun = 1;
osal_usleep(1000000);  // 等待1秒让网络同步

// 2. 切换到 OPERATIONAL
ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
ecx_writestate(&ctx, 0);
ecx_statecheck(&ctx, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE);

// 3. 检查状态
if (ctx.slavelist[0].state != EC_STATE_OPERATIONAL) {
    // 打印错误信息
    ecx_readstate(&ctx);
    for (int si = 1; si <= ctx.slavecount; si++) {
        if (slave->state != EC_STATE_OPERATIONAL) {
            printf("Slave %d State=0x%2.2x StatusCode=0x%4.4x\n", ...);
        }
    }
}
```

### 4.6 运行循环

```c
if (ctx.slavelist[0].state == EC_STATE_OPERATIONAL) {
    inOP = TRUE;
    
    // 运行5000个周期（100秒）
    for (int i = 0; i < 5000; i++) {
        // 打印过程数据
        printf("Processdata cycle %5d, Wck %3d, DCtime %12" PRId64 "...", ...);
        
        // 演示 SDO 访问
        if (sdoslave > 0) {
            ecx_SDOread(&ctx, sdoslave, 0x1018, 0x02, ...);
        }
        
        osal_usleep(20000);  // 20ms
    }
    
    dorun = 0;
    inOP = FALSE;
}
```

### 4.7 关闭流程

```c
// 1. 切换到 SAFE_OP
ctx.slavelist[0].state = EC_STATE_SAFE_OP;
ecx_writestate(&ctx, 0);
ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);

// 2. 切换到 INIT
ctx.slavelist[0].state = EC_STATE_INIT;
ecx_writestate(&ctx, 0);
ecx_statecheck(&ctx, 0, EC_STATE_INIT, EC_TIMEOUTSTATE);
```

## 五、主函数 (`main`)

```c
int main(int argc, char *argv[])
{
    // 1. 解析命令行参数
    if (argc > 2)
        cycletime = atoi(argv[2]) * 1000;  // 循环周期（微秒）
    
    if (argc > 1) {
        // 2. 创建实时线程
        osal_thread_create_rt(&threadrt, 128000, &ecatthread, NULL);
        
        // 3. 创建错误检查线程
        osal_thread_create(&thread1, 128000, &ecatcheck, NULL);
        
        // 4. 启动网络
        ecatbringup(argv[1]);
    }
    else {
        // 5. 显示可用网络适配器
        ec_find_adapters();
    }
    
    return 0;
}
```

## 六、关键概念

### 6.1 工作计数器 (Working Counter, WKC)

- **作用：** 验证数据帧是否被所有从站正确处理
- **计算：** `expectedWKC = (outputsWKC * 2) + inputsWKC`
- **检查：** 如果 `wkc != expectedWKC`，说明有从站未响应

### 6.2 PDO 映射

- **IOmap**: 连续的内存缓冲区，包含所有从站的输入输出数据
- **映射过程：** `ecx_config_map_group()` 将每个从站的 PDO 映射到 IOmap 的特定位置
- **访问：** 通过 `slave->outputs` 和 `slave->inputs` 指针访问

### 6.3 分布式时钟 (Distributed Clock, DC)

- **作用：** 同步所有从站的时钟
- **配置：** `ecx_configdc()` 配置 DC 参数
- **同步：** 使用 PI 控制器调整 Linux 系统时间与 DC 时间同步

### 6.4 邮箱通信

- **用途：** 非周期性数据交换（SDO、FoE、EoE 等）
- **处理：** `ecx_mbxhandler()` 在实时循环中处理邮箱消息
- **类型：** CoE (CANopen over EtherCAT)、FoE、EoE 等

## 七、程序执行流程图

```
main()
  │
  ├─> 创建实时线程 (ecatthread)
  │     │
  │     └─> 等待 mappingdone
  │     └─> 周期性循环：
  │           ├─> 接收过程数据
  │           ├─> 检查 WKC
  │           ├─> DC 时间同步
  │           ├─> 处理邮箱
  │           └─> 发送过程数据
  │
  ├─> 创建错误检查线程 (ecatcheck)
  │     │
  │     └─> 周期性检查从站状态
  │           ├─> 读取状态
  │           ├─> 处理错误
  │           └─> 尝试恢复
  │
  └─> ecatbringup()
        │
        ├─> ecx_init()              // 初始化接口
        ├─> ecx_config_init()       // 扫描从站
        ├─> ecx_config_map_group()   // 映射 PDO
        ├─> ecx_configdc()          // 配置 DC
        ├─> 添加邮箱处理器
        ├─> 切换到 OPERATIONAL
        ├─> 运行循环（打印数据、SDO 访问）
        └─> 关闭（SAFE_OP → INIT）
```

## 八、总结

### 8.1 核心设计思想

1. **多线程架构**
   - 实时线程：保证周期性数据交换的实时性
   - 错误检查线程：监控从站状态，处理异常

2. **状态机管理**
   - 严格按照 EtherCAT 状态机转换
   - 每个状态转换后都进行状态检查

3. **错误处理**
   - 工作计数器监控数据交换
   - 从站状态监控和自动恢复

4. **时间同步**
   - 使用 PI 控制器实现高精度时间同步
   - 支持分布式时钟

### 8.2 适用场景

- EtherCAT 网络基础测试
- 从站扫描和配置验证
- PDO 数据交换测试
- 分布式时钟同步测试
- 错误处理和恢复测试

### 8.3 扩展方向

- 添加特定从站的控制逻辑（如电机控制）
- 实现更复杂的错误处理策略
- 添加数据记录和分析功能
- 实现网络配置保存和加载




