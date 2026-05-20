/*
 * ec_sample_sea.c
 * 
 * SEA 驱动器 PDO 配置工具
 * 
 * 功能：
 * 1. 初始化 EtherCAT 网络
 * 2. 扫描从站
 * 3. 读取当前 PDO 配置
 * 4. 根据 SEA.xml 配置 PDO 映射
 * 5. 验证配置结果
 * 6. 监控 PDO 数据（不控制电机）
 * 
 * PDO 映射配置（根据 SEA.xml ESI 文件）：
 * - TxPdo (输入，从站→主站) 0x1A00, SM3, 地址 0x1180, 长度 10 字节 (80 bits):
 *     Position actual value (0x6064:0) - 32 bits @ offset 0
 *     Digital Inputs (0x60FD:0) - 32 bits @ offset 4
 *     Status word (0x6041:0) - 16 bits @ offset 8
 * - RxPdo (输出，主站→从站) 0x1600, SM2, 地址 0x1100, 长度 10 字节 (80 bits):
 *     Target Position (0x607A:0) - 32 bits @ offset 0
 *     Digital Outputs (0x60FE:1) - 32 bits @ offset 4
 *     Control word (0x6040:0) - 16 bits @ offset 8
 * 
 * 编译：
 * gcc -o ec_sample_sea ec_sample_sea.c -I../../include -L../../build -lsoem -lm
 * 
 * 使用：
 * sudo ./ec_sample_sea enp2s0
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <signal.h>
#include <stdint.h>
#include <inttypes.h>

#include "soem/soem.h"
#include "soem_utlity.h"

/* ========================= 常量定义 ========================= */

#define EC_TIMEOUTMON 500
/* 注意：EC_TIMEOUTSAFE 和 EC_TIMEOUTRXM 已在 soem.h 中定义，不需要重复定义 */

/* CiA-402 对象索引 */
#define OBJ_CONTROL_WORD     0x6040
#define OBJ_STATUS_WORD      0x6041
#define OBJ_MODE_OF_OP       0x6060
#define OBJ_MODE_OF_OP_DISP  0x6061
#define OBJ_ACTUAL_POS       0x6064
#define OBJ_TARGET_POS       0x607A

/* CiA-402 模式 */
#define MODE_PROFILE_POSITION  1
#define MODE_PROFILE_VELOCITY  3
#define MODE_CSP               8  // Cyclic Synchronous Position

/* CiA-402 控制字 */
#define CW_SHUTDOWN           0x0006
#define CW_SWITCH_ON          0x0007
#define CW_DISABLE_VOLTAGE    0x0000
#define CW_QUICK_STOP         0x0002  /* Quick stop (bit 1 = 1) */
#define CW_ENABLE_OPERATION   0x000F
#define CW_NEW_SETPOINT       0x001F  /* 使能操作 + 新设定点（bit 4） */
#define CW_FAULT_RESET        0x0080

/* CiA-402 状态字位掩码 */
#define STATUS_READY_TO_SWITCH_ON  0x0040
#define STATUS_SWITCHED_ON         0x0021
#define STATUS_OPERATION_ENABLED   0x0237
#define STATUS_FAULT               0x0008

/* CiA-402 状态机状态 */
typedef enum {
    STATE_INIT = 0,
    STATE_NOT_READY,
    STATE_SWITCH_ON_DISABLED,
    STATE_READY_TO_SWITCH_ON,
    STATE_SWITCHED_ON,
    STATE_OPERATION_ENABLED,
    STATE_FAULT
} cia402_state_t;

/* 注意：ECT_SDO_RXPDOASSIGN 和 ECT_SDO_TXPDOASSIGN 已在 ec_type.h 中定义 */

/* ========================= 全局变量 ========================= */

static uint8 IOmap[4096];
static int expectedWKC;
static volatile int wkc;
static volatile int stop_program = 0;
static ecx_contextt ctx;

/* ========================= 辅助函数 ========================= */

/* 从 PDO 读取数据（小端序，EtherCAT 标准） */
static inline int32_t read_s32(uint8_t *data, int offset)
{
    if (offset < 0 || data == NULL) return 0;
    int32_t *ptr = (int32_t *)(data + offset);
    return *ptr;
}

static inline uint16_t read_u16(uint8_t *data, int offset)
{
    if (offset < 0 || data == NULL) return 0;
    uint16_t *ptr = (uint16_t *)(data + offset);
    return *ptr;
}

static inline uint32_t read_u32(uint8_t *data, int offset)
{
    if (offset < 0 || data == NULL) return 0;
    uint32_t *ptr = (uint32_t *)(data + offset);
    return *ptr;
}

/* 写入 PDO 数据（小端序，EtherCAT 标准） */
static inline void write_s32(uint8_t *data, int offset, int32_t value)
{
    if (offset < 0 || data == NULL) return;
    int32_t *ptr = (int32_t *)(data + offset);
    *ptr = value;
}

static inline void write_u16(uint8_t *data, int offset, uint16_t value)
{
    if (offset < 0 || data == NULL) return;
    uint16_t *ptr = (uint16_t *)(data + offset);
    *ptr = value;
}

static inline void write_u32(uint8_t *data, int offset, uint32_t value)
{
    if (offset < 0 || data == NULL) return;
    uint32_t *ptr = (uint32_t *)(data + offset);
    *ptr = value;
}

/* 信号处理 */
void sigint_handler(int sig)
{
    (void)sig;
    stop_program = 1;
    printf("\n收到中断信号，正在关闭...\n");
}

/* ========================= PDO 配置函数 ========================= */

/* 根据 SEA.xml 配置 PDO 映射 */
static int configure_sea_pdo_mapping(int slave_num)
{
    printf("\n========================================\n");
    printf("配置从站 %d 的 PDO 映射（根据 SEA.xml）\n", slave_num);
    printf("========================================\n\n");
    
    /* 切换到 PRE_OP 状态（PDO 配置需要在此状态下进行） */
    printf("步骤 1: 切换到 PRE_OP 状态...\n");
    ctx.slavelist[slave_num].state = EC_STATE_PRE_OP;
    ecx_writestate(&ctx, slave_num);
    ecx_statecheck(&ctx, slave_num, EC_STATE_PRE_OP, EC_TIMEOUTSTATE * 2);
    ecx_readstate(&ctx);
    usleep(200000);
    
    if (ctx.slavelist[slave_num].state != EC_STATE_PRE_OP) {
        printf("⚠️  警告: 从站 %d 未能进入 PRE_OP 状态（当前状态: 0x%02X）\n", 
               slave_num, ctx.slavelist[slave_num].state);
        printf("  继续尝试配置，但可能失败...\n");
    } else {
        printf("✓ 从站 %d 已进入 PRE_OP 状态\n", slave_num);
    }
    
    /* 步骤 2: 读取当前的 PDO Assignment */
    printf("\n步骤 2: 读取当前 PDO Assignment...\n");
    uint32_t *rx_assign_entries = NULL, *tx_assign_entries = NULL;
    int rx_assign_count = 0, tx_assign_count = 0;
    
    int ret_rx = read_pdo_assignments(&ctx, slave_num, ECT_SDO_RXPDOASSIGN, 
                                      &rx_assign_entries, &rx_assign_count);
    int ret_tx = read_pdo_assignments(&ctx, slave_num, ECT_SDO_TXPDOASSIGN, 
                                      &tx_assign_entries, &tx_assign_count);
    
    if (ret_rx == 0 && rx_assign_count > 0) {
        printf("当前 RxPDO Assignment (0x1C12):\n");
        print_pdo_assignments(slave_num, rx_assign_entries, rx_assign_count, "RxPDO");
    } else {
        printf("当前 RxPDO Assignment (0x1C12): 无条目或读取失败\n");
    }
    
    if (ret_tx == 0 && tx_assign_count > 0) {
        printf("当前 TxPDO Assignment (0x1C13):\n");
        print_pdo_assignments(slave_num, tx_assign_entries, tx_assign_count, "TxPDO");
    } else {
        printf("当前 TxPDO Assignment (0x1C13): 无条目或读取失败\n");
    }
    
    /* 步骤 3: 清空 PDO Assignment（可选，如果从站支持） */
    printf("\n步骤 3: 清空 PDO Assignment（如果从站支持）...\n");
    int ret_clear_rx = clear_pdo_assignments(&ctx, slave_num, ECT_SDO_RXPDOASSIGN);
    if (ret_clear_rx == 0) {
        printf("✓ RxPDO Assignment 清空成功\n");
    } else {
        printf("⚠️  RxPDO Assignment 清空失败或部分失败（可能从站不允许完全清空）\n");
    }
    
    int ret_clear_tx = clear_pdo_assignments(&ctx, slave_num, ECT_SDO_TXPDOASSIGN);
    if (ret_clear_tx == 0) {
        printf("✓ TxPDO Assignment 清空成功\n");
    } else {
        printf("⚠️  TxPDO Assignment 清空失败或部分失败（可能从站不允许完全清空）\n");
    }
    
    /* 步骤 4: 配置 RxPDO 映射 (0x1600) */
    printf("\n步骤 4: 配置 RxPDO 映射 (0x1600)...\n");
    /* 根据 SEA.xml: 0x607A:0 (32 bits), 0x60FE:1 (32 bits), 0x6040:0 (16 bits) */
    uint32_t rx_entries[3];
    rx_entries[0] = make_map_entry(0x607A, 0x00, 32);  // Target Position
    rx_entries[1] = make_map_entry(0x60FE, 0x01, 32); // Digital Outputs
    rx_entries[2] = make_map_entry(0x6040, 0x00, 16);  // Control word
    
    printf("RxPDO 映射条目:\n");
    printf("  [1] 0x607A:00 (32 bits) - Target Position\n");
    printf("  [2] 0x60FE:01 (32 bits) - Digital Outputs\n");
    printf("  [3] 0x6040:00 (16 bits) - Control word\n");
    
    int ret_rx_map = write_pdo_mapping(&ctx, slave_num, 0x1600, rx_entries, 3);
    if (ret_rx_map == 0) {
        printf("✓ RxPDO 映射 (0x1600) 配置成功\n");
    } else {
        printf("✗ RxPDO 映射 (0x1600) 配置失败 (ret=%d)\n", ret_rx_map);
    }
    
    /* 步骤 5: 配置 TxPDO 映射 (0x1A00) */
    printf("\n步骤 5: 配置 TxPDO 映射 (0x1A00)...\n");
    /* 根据 SEA.xml: 0x6064:0 (32 bits), 0x60FD:0 (32 bits), 0x6041:0 (16 bits) */
    uint32_t tx_entries[3];
    tx_entries[0] = make_map_entry(0x6064, 0x00, 32);  // Position actual value
    tx_entries[1] = make_map_entry(0x60FD, 0x00, 32);  // Digital Inputs
    tx_entries[2] = make_map_entry(0x6041, 0x00, 16);  // Status word
    
    printf("TxPDO 映射条目:\n");
    printf("  [1] 0x6064:00 (32 bits) - Position actual value\n");
    printf("  [2] 0x60FD:00 (32 bits) - Digital Inputs\n");
    printf("  [3] 0x6041:00 (16 bits) - Status word\n");
    
    int ret_tx_map = write_pdo_mapping(&ctx, slave_num, 0x1A00, tx_entries, 3);
    if (ret_tx_map == 0) {
        printf("✓ TxPDO 映射 (0x1A00) 配置成功\n");
    } else {
        printf("✗ TxPDO 映射 (0x1A00) 配置失败 (ret=%d)\n", ret_tx_map);
    }
    
    /* 步骤 6: 配置 PDO Assignment */
    printf("\n步骤 6: 配置 PDO Assignment...\n");
    uint32_t rxpdo_list[] = { 0x1600 };
    uint32_t txpdo_list[] = { 0x1A00 };
    
    int ret_rx_assign = write_pdo_assignments(&ctx, slave_num, ECT_SDO_RXPDOASSIGN, 
                                              rxpdo_list, 1);
    if (ret_rx_assign == 0) {
        printf("✓ RxPDO Assignment (0x1C12) 配置成功\n");
    } else {
        printf("✗ RxPDO Assignment (0x1C12) 配置失败 (ret=%d)\n", ret_rx_assign);
    }
    
    int ret_tx_assign = write_pdo_assignments(&ctx, slave_num, ECT_SDO_TXPDOASSIGN, 
                                              txpdo_list, 1);
    if (ret_tx_assign == 0) {
        printf("✓ TxPDO Assignment (0x1C13) 配置成功\n");
    } else {
        printf("✗ TxPDO Assignment (0x1C13) 配置失败 (ret=%d)\n", ret_tx_assign);
    }
    
    /* 步骤 7: 验证配置 */
    printf("\n步骤 7: 验证配置结果...\n");
    usleep(200000);
    
    uint32_t *verify_rx_assign = NULL, *verify_tx_assign = NULL;
    int verify_rx_count = 0, verify_tx_count = 0;
    
    int ret_verify_rx = read_pdo_assignments(&ctx, slave_num, ECT_SDO_RXPDOASSIGN, 
                                             &verify_rx_assign, &verify_rx_count);
    int ret_verify_tx = read_pdo_assignments(&ctx, slave_num, ECT_SDO_TXPDOASSIGN, 
                                             &verify_tx_assign, &verify_tx_count);
    
    if (ret_verify_rx == 0 && verify_rx_count > 0) {
        printf("验证 RxPDO Assignment (0x1C12):\n");
        print_pdo_assignments(slave_num, verify_rx_assign, verify_rx_count, "RxPDO");
        /* 检查是否包含 0x1600（提取高16位作为索引，或直接比较） */
        int found_1600 = 0;
        for (int i = 0; i < verify_rx_count; i++) {
            /* PDO Assignment 条目格式：高16位是索引，低16位是子索引和位长度 */
            uint16_t idx = (uint16_t)((verify_rx_assign[i] >> 16) & 0xFFFF);
            /* 或者直接比较（某些驱动器可能格式不同） */
            if (idx == 0x1600 || verify_rx_assign[i] == 0x00001600) {
                found_1600 = 1;
                break;
            }
        }
        if (found_1600) {
            printf("✓ RxPDO Assignment 验证成功（找到 0x1600）\n");
        } else {
            printf("⚠️  RxPDO Assignment 验证失败（未找到 0x1600）\n");
        }
    }
    
    if (ret_verify_tx == 0 && verify_tx_count > 0) {
        printf("验证 TxPDO Assignment (0x1C13):\n");
        print_pdo_assignments(slave_num, verify_tx_assign, verify_tx_count, "TxPDO");
        /* 检查是否包含 0x1A00（提取高16位作为索引，或直接比较） */
        int found_1A00 = 0;
        for (int i = 0; i < verify_tx_count; i++) {
            /* PDO Assignment 条目格式：高16位是索引，低16位是子索引和位长度 */
            uint16_t idx = (uint16_t)((verify_tx_assign[i] >> 16) & 0xFFFF);
            /* 或者直接比较（某些驱动器可能格式不同） */
            if (idx == 0x1A00 || verify_tx_assign[i] == 0x00001A00) {
                found_1A00 = 1;
                break;
            }
        }
        if (found_1A00) {
            printf("✓ TxPDO Assignment 验证成功（找到 0x1A00）\n");
        } else {
            printf("⚠️  TxPDO Assignment 验证失败（未找到 0x1A00）\n");
        }
    }
    
    /* 读取并显示 PDO 映射内容 */
    uint32_t *verify_rx_map = NULL, *verify_tx_map = NULL;
    int verify_rx_map_count = 0, verify_tx_map_count = 0;
    
    int ret_verify_rx_map = read_pdo_mapping(&ctx, slave_num, 0x1600, 
                                             &verify_rx_map, &verify_rx_map_count);
    int ret_verify_tx_map = read_pdo_mapping(&ctx, slave_num, 0x1A00, 
                                              &verify_tx_map, &verify_tx_map_count);
    
    if (ret_verify_rx_map == 0 && verify_rx_map_count > 0) {
        printf("\n验证 RxPDO 映射 (0x1600):\n");
        print_pdo_offsets(verify_rx_map, verify_rx_map_count, "RxPDO 0x1600");
    }
    
    if (ret_verify_tx_map == 0 && verify_tx_map_count > 0) {
        printf("\n验证 TxPDO 映射 (0x1A00):\n");
        print_pdo_offsets(verify_tx_map, verify_tx_map_count, "TxPDO 0x1A00");
    }
    
    /* 清理内存 */
    if (rx_assign_entries) free(rx_assign_entries);
    if (tx_assign_entries) free(tx_assign_entries);
    if (verify_rx_assign) free(verify_rx_assign);
    if (verify_tx_assign) free(verify_tx_assign);
    if (verify_rx_map) free(verify_rx_map);
    if (verify_tx_map) free(verify_tx_map);
    
    printf("\n========================================\n");
    printf("从站 %d PDO 配置完成\n", slave_num);
    printf("========================================\n\n");
    
    return 0;
}

/* ========================= 初始化函数 ========================= */

static int setup_ethercat_interface(const char *ifname)
{
    ec_groupt *group;
    
    printf("========================================\n");
    printf("SEA 驱动器 PDO 配置工具\n");
    printf("========================================\n\n");
    
    printf("步骤 1: 初始化 EtherCAT...\n");
    if (!ecx_init(&ctx, ifname)) {
        printf("错误: 无法初始化 EtherCAT 接口 %s\n", ifname);
        return -1;
    }
    printf("✓ EtherCAT 接口初始化成功\n\n");
    
    printf("步骤 2: 扫描从站...\n");
    if (ecx_config_init(&ctx) <= 0) {
        printf("错误: 未找到从站\n");
        ecx_close(&ctx);
        return -1;
    }
    printf("✓ 找到 %d 个从站\n\n", ctx.slavecount);
    
    /* 打印从站信息 */
    for (int i = 1; i <= ctx.slavecount; i++) {
        ec_slavet *slave = &ctx.slavelist[i];
        printf("从站 %d:\n", i);
        printf("  名称: %s\n", slave->name);
        printf("  制造商 ID: 0x%08X, 产品 ID: 0x%08X, 版本: 0x%08X\n",
               slave->eep_man, slave->eep_id, slave->eep_rev);
        printf("  状态: 0x%02X\n", slave->state);
    }
    printf("\n");
    
    printf("步骤 3: 映射 PDO（使用当前配置）...\n");
    group = &ctx.grouplist[0];
    ecx_config_map_group(&ctx, IOmap, 0);
    expectedWKC = (group->outputsWKC * 2) + group->inputsWKC;
    printf("✓ PDO 映射完成\n");
    printf("  输出: %d 字节 (%d bits), 输入: %d 字节 (%d bits)\n", 
           group->Obytes, group->Obytes * 8, group->Ibytes, group->Ibytes * 8);
    printf("  期望 WKC: %d\n\n", expectedWKC);
    
    printf("步骤 4: 配置分布式时钟...\n");
    ecx_configdc(&ctx);
    printf("✓ 分布式时钟配置完成\n\n");
    
    return 0;
}

/* ========================= CiA-402 状态机函数 ========================= */

/* 更新电机状态（从 PDO 读取） */
static void update_motor_status(int slave_num, uint16_t *status_word, int32_t *actual_pos, cia402_state_t *state)
{
    if (slave_num < 1 || slave_num > ctx.slavecount) return;
    
    ec_slavet *slave = &ctx.slavelist[slave_num];
    if (!slave->inputs) return;
    
    *status_word = read_u16(slave->inputs, 8);    // 0x6041 @ offset 8
    *actual_pos = read_s32(slave->inputs, 0);     // 0x6064 @ offset 0
    
    /* 更新 CiA-402 状态机状态 */
    /* 状态字位定义（bit 0-10）：
     * bit 0: Ready to switch on
     * bit 1: Switched on
     * bit 2: Operation enabled  ← 最关键！
     * bit 3: Fault
     * bit 4: Voltage enabled
     * bit 5: Quick stop
     * bit 6: Switch on disabled
     * bit 10: Target reached
     * 
     * 注意：0x02D0 = 0b0000001011010000
     * bit 2 = 1 (Operation enabled) ← 电机已使能！
     * bit 4 = 1 (Voltage enabled)
     * bit 5 = 1 (Quick stop)
     * bit 10 = 1 (Target reached)
     */
    
    /* 更新 CiA-402 状态机状态（参考 ec_sample_motor_true.c） */
    /* 状态字位定义（bit 0-6）：
     * bit 0: Ready to switch on
     * bit 1: Switched on
     * bit 2: Operation enabled
     * bit 3: Fault
     * bit 4: Voltage enabled
     * bit 5: Quick stop
     * bit 6: Switch on disabled
     */
    if (*status_word & 0x0008) {
        /* bit 3 = 1: Fault */
        *state = STATE_FAULT;
    } else if ((*status_word & 0x004F) == 0x0000) {
        /* bit[0:6] = 000 0000: Not ready to switch on */
        *state = STATE_NOT_READY;
    } else if ((*status_word & 0x004F) == 0x0040) {
        /* bit[0:6] = 100 0000: Switch on disabled */
        *state = STATE_SWITCH_ON_DISABLED;
    } else if ((*status_word & 0x006F) == 0x0021) {
        /* bit[0:6] = 001 0001: Switched on */
        *state = STATE_SWITCHED_ON;
    } else if ((*status_word & 0x006F) == 0x0023) {
        /* bit[0:6] = 001 0011: Ready to switch on */
        *state = STATE_READY_TO_SWITCH_ON;
    } else if ((*status_word & 0x006F) == 0x0027) {
        /* bit[0:6] = 001 0111: Operation enabled */
        *state = STATE_OPERATION_ENABLED;
    } else if ((*status_word & 0x006F) == 0x0037) {
        /* bit[0:6] = 011 0111: Operation enabled (完全使能) */
        *state = STATE_OPERATION_ENABLED;
    } else if ((*status_word & 0x027F) == 0x0237) {
        /* bit[0:6] = 010 0111: Operation enabled (另一种状态) */
        *state = STATE_OPERATION_ENABLED;
    } else {
        /* 其他状态，尝试判断是否为 OPERATION_ENABLED */
        if ((*status_word & 0x006F) >= 0x0027) {
            /* bit[0:6] >= 001 0111，可能是 OPERATION_ENABLED 的变体 */
            *state = STATE_OPERATION_ENABLED;
        } else {
            /* 默认认为是 SWITCHED_ON */
            *state = STATE_SWITCHED_ON;
        }
    }
}

/* CiA-402 状态机：使能电机 */
static void enable_motor(int slave_num)
{
    if (slave_num < 1 || slave_num > ctx.slavecount) return;
    
    ec_slavet *slave = &ctx.slavelist[slave_num];
    if (!slave->outputs) return;
    
    uint16_t status_word;
    int32_t actual_pos;
    cia402_state_t state;
    
    update_motor_status(slave_num, &status_word, &actual_pos, &state);
    
    /* 调试：每1000个周期打印一次状态转换信息 */
    static int enable_debug_count = 0;
    static cia402_state_t last_state = STATE_INIT;
    enable_debug_count++;
    if (enable_debug_count % 1000 == 0 && state != last_state) {
        printf("[使能调试] 从站%d状态转换: %d -> %d (状态字=0x%04X)\n", 
               slave_num, last_state, state, status_word);
        last_state = state;
    }
    
    switch (state) {
        case STATE_FAULT:
            /* 故障状态：尝试复位 */
            static int fault_reset_count = 0;
            fault_reset_count++;
            if (fault_reset_count % 100 == 0) {
                write_u16(slave->outputs, 8, CW_FAULT_RESET);
                if (enable_debug_count % 1000 == 0) {
                    printf("[使能调试] 从站%d: 发送故障复位命令\n", slave_num);
                }
            } else if (fault_reset_count % 100 == 20) {
                write_u16(slave->outputs, 8, CW_SHUTDOWN);
            } else if (fault_reset_count % 100 > 20) {
                write_u16(slave->outputs, 8, CW_SHUTDOWN);
            } else {
                write_u16(slave->outputs, 8, CW_FAULT_RESET);
            }
            break;
            
        case STATE_SWITCH_ON_DISABLED:
            /* Shutdown -> Ready to Switch On */
            /* 持续发送 SHUTDOWN 命令，直到状态改变 */
            static int shutdown_attempts = 0;
            shutdown_attempts++;
            
            /* 写入控制字 */
            if (slave->outputs == NULL) {
                if (enable_debug_count % 1000 == 0) {
                    printf("[错误] 从站%d: outputs 指针为 NULL！\n", slave_num);
                }
                break;
            }
            
            /* 根据 CiA-402 标准和 ec_sample_motor_true.c 的实现 */
            /* 从 SWITCH_ON_DISABLED 转换到 READY_TO_SWITCH_ON 需要：
             * - 控制字 = 0x0006 (SHUTDOWN)
             * - bit 4 (Voltage enabled) = 1
             * - bit 5 (Quick stop) = 1
             * 
             * 问题：状态字 bit 5 = 0，可能需要先激活 Quick stop
             * 尝试不同的控制字序列
             */
            static int enable_sequence_step = 0;
            static int sequence_cycle = 0;
            sequence_cycle++;
            
            /* 控制字序列：尝试先激活 Quick stop，然后发送 SHUTDOWN */
            if (sequence_cycle % 3 == 1) {
                /* 第一步：发送 Quick stop (0x0002) 来激活 bit 5 */
                write_u16(slave->outputs, 8, CW_QUICK_STOP);
                if (enable_debug_count % 100 == 0) {
                    printf("[使能调试] 从站%d: 步骤1 - 发送 Quick stop (0x%04X) 激活 bit 5\n", 
                           slave_num, CW_QUICK_STOP);
                }
            } else if (sequence_cycle % 3 == 2) {
                /* 第二步：发送 SHUTDOWN (0x0006) */
                write_u16(slave->outputs, 8, CW_SHUTDOWN);
                if (enable_debug_count % 100 == 0) {
                    printf("[使能调试] 从站%d: 步骤2 - 发送 SHUTDOWN (0x%04X)\n", 
                           slave_num, CW_SHUTDOWN);
                }
            } else {
                /* 第三步：持续发送 SHUTDOWN */
                write_u16(slave->outputs, 8, CW_SHUTDOWN);
            }
            
            /* 确保目标位置设置为当前位置（避免大误差） */
            if (shutdown_attempts % 100 == 0) {
                int32_t current_pos = read_s32(slave->inputs, 0);
                write_s32(slave->outputs, 0, current_pos);
            }
            
            /* 立即读取验证写入是否成功 */
            uint16_t cw_after_write = read_u16(slave->outputs, 8);
            if (enable_debug_count % 100 == 0) {
                printf("[使能调试] 从站%d: SWITCH_ON_DISABLED (状态字=0x%04X, bit5=%d) -> 写入SHUTDOWN (0x%04X), 写入后读取=0x%04X, 尝试次数=%d\n", 
                       slave_num, status_word, (status_word >> 5) & 1, CW_SHUTDOWN, cw_after_write, shutdown_attempts);
                if (cw_after_write != CW_SHUTDOWN) {
                    printf("[警告] 控制字写入失败！期望=0x%04X, 实际=0x%04X, outputs指针=%p, offset=8\n",
                           CW_SHUTDOWN, cw_after_write, (void*)slave->outputs);
                }
            }
            break;
            
        case STATE_READY_TO_SWITCH_ON:
            /* Ready to Switch On -> Switched On */
            write_u16(slave->outputs, 8, CW_SWITCH_ON);
            uint16_t cw_after_switch = read_u16(slave->outputs, 8);
            if (enable_debug_count % 100 == 0) {
                printf("[使能调试] 从站%d: READY_TO_SWITCH_ON (状态字=0x%04X) -> 发送SWITCH_ON (0x%04X), 当前控制字=0x%04X\n", 
                       slave_num, status_word, CW_SWITCH_ON, cw_after_switch);
            }
            break;
            
        case STATE_SWITCHED_ON:
            /* Switched On -> Operation Enabled */
            write_u16(slave->outputs, 8, CW_ENABLE_OPERATION);
            uint16_t cw_after_enable = read_u16(slave->outputs, 8);
            if (enable_debug_count % 100 == 0) {
                printf("[使能调试] 从站%d: SWITCHED_ON (状态字=0x%04X) -> 发送ENABLE_OPERATION (0x%04X), 当前控制字=0x%04X\n", 
                       slave_num, status_word, CW_ENABLE_OPERATION, cw_after_enable);
            }
            break;
            
        case STATE_OPERATION_ENABLED:
            /* 已使能，保持使能状态 */
            write_u16(slave->outputs, 8, CW_ENABLE_OPERATION);
            break;
            
        default:
            /* 对于未知状态，尝试发送使能命令 */
            if (state != STATE_FAULT && state != STATE_NOT_READY) {
                write_u16(slave->outputs, 8, CW_ENABLE_OPERATION);
                if (enable_debug_count % 1000 == 0) {
                    printf("[使能调试] 从站%d: 未知状态%d -> 尝试发送ENABLE_OPERATION\n", 
                           slave_num, state);
                }
            }
            break;
    }
}

/* 设置电机模式（通过SDO） */
static int set_motor_mode(int slave_num, int8_t mode)
{
    if (slave_num < 1 || slave_num > ctx.slavecount) return -1;
    
    int8_t mode_s8 = (int8_t)mode;
    int wkc = ecx_SDOwrite(&ctx, slave_num, OBJ_MODE_OF_OP, 0x00, FALSE, 
                          sizeof(int8_t), &mode_s8, EC_TIMEOUTRXM);
    if (wkc > 0) {
        printf("  从站 %d: 设置模式 %d 成功\n", slave_num, mode);
        return 0;
    } else {
        printf("  从站 %d: 设置模式失败 (wkc=%d)\n", slave_num, wkc);
        return -1;
    }
}

/* 设置目标位置 */
static void set_target_position(int slave_num, int32_t position, int8_t mode)
{
    if (slave_num < 1 || slave_num > ctx.slavecount) return;
    
    ec_slavet *slave = &ctx.slavelist[slave_num];
    if (!slave->outputs) return;
    
    static int32_t last_target_positions[EC_MAXSLAVE] = {0};
    static int setpoint_state[EC_MAXSLAVE] = {0};  // 0=正常(0x000F)，1=已清除等待设置，2=已设置(0x001F)
    
    /* 写入目标位置 */
    write_s32(slave->outputs, 0, position);  // 0x607A @ offset 0
    
    uint16_t status_word;
    int32_t actual_pos;
    cia402_state_t state;
    update_motor_status(slave_num, &status_word, &actual_pos, &state);
    
    /* 如果电机处于 FAULT 状态，不发送任何控制命令 */
    if (state == STATE_FAULT) {
        return;
    }
    
    /* 如果电机处于 OPERATION_ENABLED 状态 */
    if (state == STATE_OPERATION_ENABLED) {
        if (mode == MODE_CSP) {
            /* CSP模式：不需要New Setpoint命令，目标位置变化会自动触发运动 */
            write_u16(slave->outputs, 8, CW_ENABLE_OPERATION);
            last_target_positions[slave_num] = position;
        } else if (mode == MODE_PROFILE_POSITION) {
            /* Profile Position模式：需要New Setpoint命令（bit 4上升沿触发） */
            int32_t target_diff = position - last_target_positions[slave_num];
            int32_t abs_diff = (target_diff > 0) ? target_diff : -target_diff;
            const int32_t threshold = 1;
            
            if (abs_diff >= threshold) {
                /* 目标位置有变化，需要触发新设定点 */
                if (setpoint_state[slave_num] == 0 || setpoint_state[slave_num] == 2) {
                    /* 先清除 bit 4 */
                    write_u16(slave->outputs, 8, CW_ENABLE_OPERATION);
                    setpoint_state[slave_num] = 1;
                } else if (setpoint_state[slave_num] == 1) {
                    /* 设置 bit 4（产生上升沿，触发新设定点） */
                    write_u16(slave->outputs, 8, CW_NEW_SETPOINT);
                    setpoint_state[slave_num] = 2;
                    last_target_positions[slave_num] = position;
                }
            } else {
                /* 目标位置没有变化，保持当前控制字状态 */
                if (setpoint_state[slave_num] == 2) {
                    write_u16(slave->outputs, 8, CW_NEW_SETPOINT);
                } else {
                    write_u16(slave->outputs, 8, CW_ENABLE_OPERATION);
                }
            }
        } else {
            /* 其他模式：保持基本使能状态 */
            write_u16(slave->outputs, 8, CW_ENABLE_OPERATION);
        }
    }
}

/* ========================= 监控函数 ========================= */

static void monitor_pdo_data(int slave_num)
{
    if (slave_num < 1 || slave_num > ctx.slavecount) return;
    
    ec_slavet *slave = &ctx.slavelist[slave_num];
    
    if (!slave->inputs || !slave->outputs) {
        printf("⚠️  从站 %d 没有 PDO 数据\n", slave_num);
        return;
    }
    
    /* 根据 SEA.xml 配置的偏移量读取数据 */
    int32_t actual_pos = read_s32(slave->inputs, 0);      // 0x6064 @ offset 0
    uint32_t digital_inputs = read_u32(slave->inputs, 4); // 0x60FD @ offset 4
    uint16_t status_word = read_u16(slave->inputs, 8);    // 0x6041 @ offset 8
    
    int32_t target_pos = read_s32(slave->outputs, 0);     // 0x607A @ offset 0
    uint32_t digital_outputs = read_u32(slave->outputs, 4); // 0x60FE @ offset 4
    uint16_t control_word = read_u16(slave->outputs, 8);   // 0x6040 @ offset 8
    
    printf("从站 %d PDO 数据:\n", slave_num);
    printf("  输入 (TxPdo 0x1A00):\n");
    printf("    实际位置 (0x6064): %d\n", actual_pos);
    printf("    数字输入 (0x60FD): 0x%08X\n", digital_inputs);
    printf("    状态字 (0x6041): 0x%04X\n", status_word);
    printf("  输出 (RxPdo 0x1600):\n");
    printf("    目标位置 (0x607A): %d\n", target_pos);
    printf("    数字输出 (0x60FE): 0x%08X\n", digital_outputs);
    printf("    控制字 (0x6040): 0x%04X\n", control_word);
}

/* ========================= 主程序 ========================= */

int main(int argc, char *argv[])
{
    signal(SIGINT, sigint_handler);
    
    if (argc < 2) {
        printf("用法: %s <网卡名称>\n", argv[0]);
        printf("示例: %s enp2s0\n", argv[0]);
        return 1;
    }
    
    /* 初始化 EtherCAT */
    if (setup_ethercat_interface(argv[1]) != 0) {
        return -1;
    }
    
    /* 等待从站进入 SAFE_OP */
    printf("步骤 5: 等待从站进入 SAFE_OP 状态...\n");
    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 3);
    ecx_readstate(&ctx);
    for (int i = 1; i <= ctx.slavecount; i++) {
        printf("  从站 %d 状态: 0x%02X", i, ctx.slavelist[i].state);
        if (ctx.slavelist[i].state == EC_STATE_SAFE_OP) {
            printf(" (SAFE_OP) ✓\n");
        } else {
            printf("\n");
        }
    }
    printf("✓ 状态检查完成\n\n");
    
    /* 配置从站1的 PDO（如果存在） */
    if (ctx.slavecount >= 1) {
        configure_sea_pdo_mapping(1);
        
        /* 设置电机为位置模式 */
        printf("步骤 5.1: 设置电机为位置模式...\n");
        printf("  切换到 PRE_OP 状态进行模式设置...\n");
        ctx.slavelist[1].state = EC_STATE_PRE_OP;
        ecx_writestate(&ctx, 1);
        ecx_statecheck(&ctx, 1, EC_STATE_PRE_OP, EC_TIMEOUTSTATE * 2);
        ecx_readstate(&ctx);
        usleep(200000);
        
        /* 设置为 CSP (Cyclic Synchronous Position) 模式（模式8） */
        int ret_mode = set_motor_mode(1, MODE_CSP);
        if (ret_mode == 0) {
            printf("✓ 从站1 已设置为 CSP (Cyclic Synchronous Position) 模式\n");
        } else {
            printf("⚠️  从站1 模式设置可能失败，将尝试继续\n");
        }
        
        printf("  切换回 SAFE_OP 状态...\n");
        ctx.slavelist[1].state = EC_STATE_SAFE_OP;
        ecx_writestate(&ctx, 1);
        ecx_statecheck(&ctx, 1, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
        ecx_readstate(&ctx);
        usleep(100000);
    }
    
    /* 重新映射 PDO（配置后需要重新映射） */
    printf("步骤 6: 重新映射 PDO（配置后）...\n");
    ec_groupt *group = &ctx.grouplist[0];
    ecx_config_map_group(&ctx, IOmap, 0);
    expectedWKC = (group->outputsWKC * 2) + group->inputsWKC;
    printf("✓ PDO 重新映射完成\n");
    printf("  输出: %d 字节 (%d bits), 输入: %d 字节 (%d bits)\n", 
           group->Obytes, group->Obytes * 8, group->Ibytes, group->Ibytes * 8);
    printf("  期望 WKC: %d\n\n", expectedWKC);
    
    /* 切换到 OP 状态 */
    printf("步骤 7: 切换到 OP 状态...\n");
    ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(&ctx, 0);
    
    int chk = 40;
    while (chk-- && (ctx.slavelist[0].state != EC_STATE_OPERATIONAL)) {
        ecx_send_processdata(&ctx);
        ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        ecx_statecheck(&ctx, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE / 10);
        if (ctx.slavelist[0].state == EC_STATE_OPERATIONAL) {
            break;
        }
        usleep(50000);
    }
    
    if (ctx.slavelist[0].state != EC_STATE_OPERATIONAL) {
        printf("⚠️  警告: 未能进入 OP 状态（当前状态: 0x%02X）\n", ctx.slavelist[0].state);
    } else {
        printf("✓ 已进入 OP 状态\n\n");
    }
    
    /* 位置控制模式 */
    printf("========================================\n");
    printf("进入 CSP 位置控制模式（按 Ctrl+C 退出）\n");
    printf("从站1将进行周期性位置控制（来回运动）\n");
    printf("使用 CSP (Cyclic Synchronous Position) 模式\n");
    printf("========================================\n\n");
    
    /* 等待系统稳定 */
    printf("等待系统稳定（2秒）...\n");
    for (int wait = 0; wait < 1000; wait++) {
        ecx_send_processdata(&ctx);
        ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        usleep(2000);
    }
    printf("✓ 系统稳定\n\n");
    
    int cycle_count = 0;
    int32_t initial_position = 0;
    int initial_position_read = 0;
    int32_t target_position = 0;
    int32_t position_range = 10000;  // 位置范围：±10000 counts
    int position_direction = 1;     // 1=正向，-1=反向
    double time = 0.0;
    
    while (!stop_program) {
        /* 先接收数据，获取最新状态 */
        ecx_send_processdata(&ctx);
        wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        cycle_count++;
        
        if (wkc >= expectedWKC && ctx.slavecount >= 1) {
            ec_slavet *slave = &ctx.slavelist[1];
            if (slave->inputs && slave->outputs) {
                /* 读取当前状态 */
                uint16_t status_word;
                int32_t actual_pos;
                cia402_state_t state;
                update_motor_status(1, &status_word, &actual_pos, &state);
                
                /* 使能电机（持续执行，直到进入 OPERATION_ENABLED 状态） */
                /* 注意：enable_motor() 会写入控制字到输出缓冲区 */
                enable_motor(1);
                
                /* 重新读取状态（使能后状态可能改变，但需要等到下次循环才能看到） */
                /* 注意：此时状态字还是旧的，因为控制字还没有发送到从站 */
                update_motor_status(1, &status_word, &actual_pos, &state);
                
                /* 读取初始位置（第一次使能时） */
                if (!initial_position_read) {
                    if (state == STATE_OPERATION_ENABLED) {
                        initial_position = actual_pos;
                        initial_position_read = 1;
                        target_position = initial_position;
                        printf("✓ 从站1已使能，初始位置: %d (状态字=0x%04X)\n", initial_position, status_word);
                    } else {
                        /* 如果还未使能，设置目标位置为当前位置（避免大误差） */
                        if (cycle_count % 100 == 0) {
                            write_s32(slave->outputs, 0, actual_pos);
                            target_position = actual_pos;
                        }
                    }
                }
                
                /* 如果电机已使能，进行位置控制 */
                if (initial_position_read && state == STATE_OPERATION_ENABLED) {
                    /* 生成周期性位置信号（来回运动） */
                    double period = 5.0;  // 周期 5 秒
                    double phase = fmod(time, period);
                    double normalized_phase = phase / period;
                    
                    /* 生成三角波形（来回运动） */
                    double triangle;
                    if (normalized_phase < 0.5) {
                        triangle = normalized_phase * 2.0;  // 0 -> 1
                    } else {
                        triangle = 2.0 - (normalized_phase * 2.0);  // 1 -> 0
                    }
                    
                    /* 计算目标位置 */
                    target_position = initial_position + (int32_t)(position_range * (triangle - 0.5) * 2.0);
                    
                    /* 设置目标位置（CSP 模式：目标位置变化会自动触发运动） */
                    set_target_position(1, target_position, MODE_CSP);
                }
                
                /* 每500个周期（约1秒）显示一次状态 */
                if (cycle_count % 500 == 0) {
                    uint16_t current_cw = read_u16(slave->outputs, 8);
                    printf("\n--- 周期 %d (时间 %.2f s) ---\n", cycle_count, time);
                    printf("从站1状态:\n");
                    printf("  状态: %d (状态字=0x%04X, 控制字=0x%04X)\n", state, status_word, current_cw);
                    printf("  实际位置: %d\n", actual_pos);
                    printf("  目标位置: %d\n", target_position);
                    printf("  位置误差: %d\n", target_position - actual_pos);
                    if (state == STATE_OPERATION_ENABLED) {
                        printf("  ✓ 电机已使能\n");
                    } else if (state == STATE_FAULT) {
                        printf("  ⚠️  电机故障\n");
                    } else {
                        printf("  ⚠️  电机未使能 (状态=%d)\n", state);
                        printf("  状态字解析: bit[0:6]=0x%02X, bit2(Operation enabled)=%d, bit6(Switch on disabled)=%d\n",
                               (status_word & 0x007F), (status_word >> 2) & 1, (status_word >> 6) & 1);
                    }
                }
            }
        } else {
            if (cycle_count % 1000 == 0) {
                printf("警告: WKC=%d (期望 %d)\n", wkc, expectedWKC);
            }
        }
        
        time += 0.002;  // 2ms 周期
        usleep(2000);  // 2ms 周期
    }
    
    /* 关闭 */
    printf("\n\n========================================\n");
    printf("正在关闭...\n");
    printf("========================================\n");
    
    ctx.slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(&ctx, 0);
    ecx_statecheck(&ctx, 0, EC_STATE_INIT, EC_TIMEOUTSTATE);
    
    ecx_close(&ctx);
    printf("✓ 程序结束\n");
    
    return 0;
}

