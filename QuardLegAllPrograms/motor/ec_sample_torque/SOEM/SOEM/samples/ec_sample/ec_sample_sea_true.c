/*
 * ec_sample_sea_true.c
 * 
 * 基于 SOEM 的 SEA 驱动器多电机力矩控制示例
 * 
 * 功能：
 * 1. 同时控制最多12个电机（从站1-12），每个电机独立控制目标力矩
 * 2. 使用 0x1605 RxPdo（Fixed="1"，包含Mode of Operation和Target Torque）
 * 3. 使用 0x1A02 TxPdo（包含Torque Actual Value）
 * 4. 通过PDO设置Mode of Operation（Profile Torque Mode 4）
 * 5. 通过PDO设置Target Torque实现力矩控制
 * 6. 实时读取实际力矩反馈
 * 7. 通过终端命令单独设置每个电机的目标力矩
 * 
 * PDO 映射配置（根据 SEA.xml ESI 文件）：
 * - TxPdo (输入，从站→主站) 0x1A02, SM3, 长度 10 字节:
 *     Position actual value (0x6064:0) @ offset 0 (4 bytes)
 *     Torque actual value (0x6077:0) @ offset 4 (2 bytes)
 *     Status word (0x6041:0) @ offset 6 (2 bytes)
 *     Mode of operation display (0x6061:0) @ offset 8 (1 byte)
 * - RxPdo (输出，主站→从站) 0x1605 (Fixed="1"), SM2, 长度 16 字节:
 *     Target Position (0x607A:0) @ offset 0 (4 bytes)
 *     Target Velocity (0x60FF:0) @ offset 4 (4 bytes)
 *     Target Torque (0x6071:0) @ offset 8 (2 bytes)
 *     Max. Torque (0x6072:0) @ offset 10 (2 bytes)
 *     Control word (0x6040:0) @ offset 12 (2 bytes)
 *     Mode of operation (0x6060:0) @ offset 14 (1 byte) - 关键！
 *     Padding @ offset 15 (1 byte)
 * 
 * 编译：
 * gcc -o ec_sample_sea_true ec_sample_sea_true.c -I../../include -L../../build -lsoem -lm -lpthread
 * 
 * 使用：
 * sudo ./ec_sample_sea_true enp2s0
 * 
 * 终端命令：
 *  torque <motor_id> <torque>  - 设置指定电机的目标力矩（1-12）
 *  torqueall <torque>          - 同时设置所有电机的目标力矩
 *  status                       - 显示当前所有电机状态
 *  help                         - 显示帮助信息
 *  quit                         - 退出程序
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <signal.h>
#include <stdint.h>
#include <math.h>
#include <inttypes.h>
#include <pthread.h>
#include <termios.h>
#include <fcntl.h>
#include <errno.h>

#include "soem/soem.h"
#include "soem_utlity.h"

/* ========================= 常量定义 ========================= */

#define EC_TIMEOUTMON 500
#define CYCLE_TIME_US 500  // 500us 周期
#define MAX_SLAVES 12      // 最多支持的从站数量

/* CiA-402 对象索引 */
#define OBJ_CONTROL_WORD     0x6040
#define OBJ_STATUS_WORD      0x6041
#define OBJ_MODE_OF_OP       0x6060
#define OBJ_MODE_OF_OP_DISP  0x6061
#define OBJ_ACTUAL_POS       0x6064
#define OBJ_TARGET_POS       0x607A
#define OBJ_TARGET_TORQUE    0x6071  // Target Torque
#define OBJ_TORQUE_ACTUAL    0x6077  // Torque Actual Value
#define OBJ_MAX_TORQUE       0x6072  // Max Torque
#define OBJ_MAX_MOTOR_SPEED  0x6080  // Max Motor Speed (速度限制，Profile Torque模式需要)
#define OBJ_PROFILE_VELOCITY 0x6081  // Profile Velocity

/* CiA-402 模式 */
#define MODE_PROFILE_POSITION  1
#define MODE_PROFILE_VELOCITY  3
#define MODE_PROFILE_TORQUE    4  // Profile Torque
#define MODE_CSP               8  // Cyclic Synchronous Position

/* CiA-402 控制字 */
#define CW_SHUTDOWN           0x0006
#define CW_SWITCH_ON          0x0007
#define CW_DISABLE_VOLTAGE    0x0000
#define CW_QUICK_STOP         0x0002
#define CW_ENABLE_OPERATION   0x000F
#define CW_NEW_SETPOINT       0x001F
#define CW_FAULT_RESET        0x0080

/* CiA-402 状态字位掩码 */
#define STATUS_READY_TO_SWITCH_ON  0x0040
#define STATUS_SWITCHED_ON         0x0021
#define STATUS_OPERATION_ENABLED   0x0237
#define STATUS_FAULT               0x0008

/* ========================= 全局变量 ========================= */

static uint8 IOmap[4096];
static int expectedWKC;
static volatile int wkc;
static volatile int stop_program = 0;
static ecx_contextt ctx;

/* 电机数据结构 */
typedef struct {
    int slave_num;
    uint8_t *inputs;
    uint8_t *outputs;
    int input_size;
    int output_size;
    
    /* PDO 偏移（字节） */
    /* TxPdo 0x1A02 (10 bytes): */
    int offset_actual_pos;       // offset 0
    int offset_actual_torque;    // offset 4
    int offset_status_word;      // offset 6
    int offset_mode_disp;        // offset 8
    
    /* RxPdo 0x1605 (16 bytes): */
    int offset_target_pos;       // offset 0
    int offset_target_vel;       // offset 4
    int offset_target_torque;    // offset 8
    int offset_max_torque;       // offset 10
    int offset_control_word;     // offset 12
    int offset_mode_of_op;       // offset 14 (关键！)
    
    /* 状态 */
    uint16_t status_word;
    int32_t actual_position;
    int16_t actual_torque;
    int8_t mode_display;
    uint16_t control_word;
    int8_t mode_of_operation;
    int16_t target_torque;
    
    /* CiA-402 状态机 */
    enum {
        STATE_INIT = 0,
        STATE_NOT_READY,
        STATE_SWITCH_ON_DISABLED,
        STATE_READY_TO_SWITCH_ON,
        STATE_SWITCHED_ON,
        STATE_OPERATION_ENABLED,
        STATE_FAULT
    } cia402_state;
    
    int enabled;
    int fault;
} motor_t;

static motor_t motors[EC_MAXSLAVE];
static int motor_count = 0;
static int motor_enabled_safe[EC_MAXSLAVE] = {0};
static int motor_enabled_printed[EC_MAXSLAVE] = {0};  // 是否已打印使能消息

/* 力矩控制相关变量 */
static const uint16_t MAX_TORQUE = 1000;  // 最大力矩限制
static const uint32_t MAX_MOTOR_SPEED = 100000;  // 最大电机速度（Profile Torque模式需要速度限制）
static pthread_mutex_t cmd_mutex = PTHREAD_MUTEX_INITIALIZER;  // 命令互斥锁

/* 位置变化率跟踪（用于计算速度） */
static int32_t last_position[EC_MAXSLAVE] = {0};
static double last_position_time[EC_MAXSLAVE] = {0.0};

/* ========================= 辅助函数 ========================= */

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

static inline uint8_t read_u8(uint8_t *data, int offset)
{
    if (offset < 0 || data == NULL) return 0;
    return data[offset];
}

static inline int16_t read_s16(uint8_t *data, int offset)
{
    if (offset < 0 || data == NULL) return 0;
    int16_t *ptr = (int16_t *)(data + offset);
    return *ptr;
}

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

static inline void write_u8(uint8_t *data, int offset, uint8_t value)
{
    if (offset < 0 || data == NULL) return;
    data[offset] = value;
}

static inline void write_s16(uint8_t *data, int offset, int16_t value)
{
    if (offset < 0 || data == NULL) return;
    int16_t *ptr = (int16_t *)(data + offset);
    *ptr = value;
}

/* 初始化PDO偏移（根据0x1A02 TxPdo和0x1605 RxPdo） */
static void detect_pdo_offsets(motor_t *motor)
{
    /* TxPdo 0x1A02 (10 bytes): */
    motor->offset_actual_pos = 0;
    motor->offset_actual_torque = 4;
    motor->offset_status_word = 6;
    motor->offset_mode_disp = 8;
    
    /* RxPdo 0x1605 (16 bytes): */
    motor->offset_target_pos = 0;
    motor->offset_target_vel = 4;
    motor->offset_target_torque = 8;
    motor->offset_max_torque = 10;
    motor->offset_control_word = 12;
    motor->offset_mode_of_op = 14;  // 关键！可通过PDO设置模式
    
    /* 验证PDO大小 */
    if (motor->input_size != 10) {
        printf("⚠️  警告: 从站 %d 输入 PDO 大小 (%d 字节) 与预期 (10 字节) 不匹配\n",
               motor->slave_num, motor->input_size);
    }
    if (motor->output_size != 16) {
        printf("⚠️  警告: 从站 %d 输出 PDO 大小 (%d 字节) 与预期 (16 字节) 不匹配\n",
               motor->slave_num, motor->output_size);
    }
}

/* 更新电机状态（从PDO读取） */
static void update_motor_status(motor_t *motor)
{
    if (!motor || !motor->inputs) return;
    
    motor->status_word = read_u16(motor->inputs, motor->offset_status_word);
    motor->actual_position = read_s32(motor->inputs, motor->offset_actual_pos);
    motor->actual_torque = read_s16(motor->inputs, motor->offset_actual_torque);
    motor->mode_display = read_u8(motor->inputs, motor->offset_mode_disp);
    
    /* 更新CiA-402状态机状态
     * 状态字位定义（bit 0-10）：
     * bit 0: Ready to switch on
     * bit 1: Switched on
     * bit 2: Operation enabled  ← 最关键！
     * bit 3: Fault
     * bit 4: Voltage enabled
     * bit 5: Quick stop
     * bit 6: Switch on disabled
     * bit 10: Target reached
     * 
     * 注意：状态字0x02B7和0x06B7都表示Operation Enabled（bit 2=1）
     */
    if (motor->status_word & 0x0008) {
        /* bit 3 = 1: Fault */
        motor->cia402_state = STATE_FAULT;
        motor->fault = 1;
    } else if (motor->status_word & 0x0004) {
        /* bit 2 = 1: Operation enabled (这是最可靠的状态判断，适用于0x02B7和0x06B7等) */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x0027) {
        /* bit[0:6] = 001 0111: Operation enabled (标准状态) */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x0037) {
        /* bit[0:6] = 011 0111: Operation enabled (完全使能) */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x006B || (motor->status_word & 0x006F) == 0x026B) {
        /* bit[0:6] = 110 1011: Operation enabled (0x06B7的情况，bit 2=1) */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) >= 0x0027) {
        /* bit[0:6] >= 001 0111，且bit 2=1，可能是 OPERATION_ENABLED 的变体 */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x0023) {
        motor->cia402_state = STATE_SWITCHED_ON;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x0021) {
        motor->cia402_state = STATE_READY_TO_SWITCH_ON;
        motor->fault = 0;
    } else if (motor->status_word & 0x0040) {
        motor->cia402_state = STATE_SWITCH_ON_DISABLED;
        motor->fault = 0;
    } else {
        motor->cia402_state = STATE_NOT_READY;
        motor->fault = 0;
    }
}

/* 通过PDO设置电机模式（使用0x1605 RxPdo中的Mode of Operation） */
static void set_motor_mode_pdo(motor_t *motor, int8_t mode)
{
    if (!motor || !motor->outputs) return;
    
    write_u8(motor->outputs, motor->offset_mode_of_op, (uint8_t)mode);
    motor->mode_of_operation = mode;
}

/* 通过PDO设置最大力矩限制（使用0x1605 RxPdo中的Max Torque） */
static void set_max_torque_pdo(motor_t *motor, uint16_t max_torque)
{
    if (!motor || !motor->outputs) return;
    
    write_u16(motor->outputs, motor->offset_max_torque, max_torque);
}

/* 通过PDO设置目标力矩（使用0x1605 RxPdo中的Target Torque） */
static void set_target_torque_pdo(motor_t *motor, int16_t torque)
{
    if (!motor || !motor->outputs) return;
    
    write_s16(motor->outputs, motor->offset_target_torque, torque);
    motor->target_torque = torque;
}

/* 通过SDO设置Max Motor Speed（Profile Torque模式需要速度限制） */
static int set_max_motor_speed_sdo(int slave_num, uint32_t max_speed)
{
    if (slave_num < 1 || slave_num > ctx.slavecount) {
        return -1;
    }
    uint32_t speed_u32 = max_speed;
    int wkc = ecx_SDOwrite(&ctx, slave_num, OBJ_MAX_MOTOR_SPEED, 0x00, FALSE,
                           sizeof(uint32_t), &speed_u32, EC_TIMEOUTRXM);
    return (wkc > 0) ? 0 : -1;
}

/* 使能电机（CiA-402状态机） */
static void enable_motor(motor_t *motor)
{
    if (!motor || !motor->outputs) return;
    
    update_motor_status(motor);
    
    switch (motor->cia402_state) {
        case STATE_FAULT:
            write_u16(motor->outputs, motor->offset_control_word, CW_FAULT_RESET);
            break;
        case STATE_SWITCH_ON_DISABLED:
            write_u16(motor->outputs, motor->offset_control_word, CW_SHUTDOWN);
            break;
        case STATE_READY_TO_SWITCH_ON:
            write_u16(motor->outputs, motor->offset_control_word, CW_SWITCH_ON);
            break;
        case STATE_SWITCHED_ON:
            write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
            break;
        case STATE_OPERATION_ENABLED:
            write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
            motor->enabled = 1;
            break;
        default:
            write_u16(motor->outputs, motor->offset_control_word, CW_SHUTDOWN);
            break;
    }
}

/* ========================= EtherCAT 初始化 ========================= */

static int init_ethercat(const char *ifname)
{
    ec_groupt *group;
    
    printf("Step 1: 初始化 EtherCAT...\n");
    if (!ecx_init(&ctx, ifname)) {
        printf("错误: 无法初始化 EtherCAT 接口 %s\n", ifname);
        return -1;
    }
    printf("✓ EtherCAT 接口初始化成功\n\n");
    
    printf("Step 2: 扫描从站...\n");
    if (ecx_config_init(&ctx) <= 0) {
        printf("错误: 未找到从站\n");
        ecx_close(&ctx);
        return -1;
    }
    printf("✓ 找到 %d 个从站\n", ctx.slavecount);
    if (ctx.slavecount > MAX_SLAVES) {
        printf("⚠️  警告: 找到 %d 个从站，最多支持 %d 个，将只使用前 %d 个\n", 
               ctx.slavecount, MAX_SLAVES, MAX_SLAVES);
    }
    printf("\n");
    
    printf("Step 3: 配置PDO（使用0x1605 RxPdo和0x1A02 TxPdo）...\n");
    
    /* 配置PDO：使用Fixed PDO 0x1605（包含Mode of Operation）和0x1A02（包含Torque Actual） */
    int max_slaves = (ctx.slavecount > MAX_SLAVES) ? MAX_SLAVES : ctx.slavecount;
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        ec_slavet *slave = &ctx.slavelist[i];
        printf("  配置从站 %d 的PDO...\n", i);
        
        /* 切换到PRE_OP状态进行PDO配置 */
        slave->state = EC_STATE_PRE_OP;
        ecx_writestate(&ctx, i);
        ecx_statecheck(&ctx, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE * 2);
        ecx_readstate(&ctx);
        usleep(200000);
        
        /* 清空现有的PDO Assignment */
        clear_pdo_assignments(&ctx, i, ECT_SDO_TXPDOASSIGN);
        clear_pdo_assignments(&ctx, i, ECT_SDO_RXPDOASSIGN);
        
        /* 注意：0x1605和0x1A02都是Fixed="1"的预定义PDO，不需要配置映射，只需要分配 */
        /* 配置PDO Assignment */
        uint32_t rxpdo_list[] = { 0x1605 };  // Fixed RxPdo，包含Mode of Operation和Target Torque
        uint32_t txpdo_list[] = { 0x1A02 };  // Fixed TxPdo，包含Torque Actual Value
        write_pdo_assignments(&ctx, i, ECT_SDO_RXPDOASSIGN, rxpdo_list, 1);
        write_pdo_assignments(&ctx, i, ECT_SDO_TXPDOASSIGN, txpdo_list, 1);
        
        printf("  ✓ 从站 %d PDO配置完成（RxPdo: 0x1605, TxPdo: 0x1A02）\n", i);
        
        /* 在PRE_OP状态下通过SDO设置模式为Profile Torque（模式4） */
        int8_t mode_torque = MODE_PROFILE_TORQUE;
        int wkc_mode = ecx_SDOwrite(&ctx, i, OBJ_MODE_OF_OP, 0x00, FALSE,
                                    sizeof(int8_t), &mode_torque, EC_TIMEOUTRXM);
        if (wkc_mode > 0) {
            printf("  ✓ 从站 %d 模式已设置为 Profile Torque (模式4)\n", i);
        } else {
            printf("  ⚠️  从站 %d 模式设置失败，将在运行时通过PDO设置\n", i);
        }
        
        /* 设置Max Motor Speed（Profile Torque模式需要速度限制才能转动） */
        int ret_speed = set_max_motor_speed_sdo(i, MAX_MOTOR_SPEED);
        if (ret_speed == 0) {
            printf("  ✓ 从站 %d Max Motor Speed 已设置为 %u\n", i, MAX_MOTOR_SPEED);
        } else {
            printf("  ⚠️  从站 %d Max Motor Speed 设置失败\n", i);
        }
        
        /* 切换回SAFE_OP状态 */
        slave->state = EC_STATE_SAFE_OP;
        ecx_writestate(&ctx, i);
        ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
        ecx_readstate(&ctx);
        usleep(200000);
    }
    
    /* 重新扫描从站配置以更新PDO大小 */
    ecx_config_init(&ctx);
    
    group = &ctx.grouplist[0];
    ecx_config_map_group(&ctx, IOmap, 0);
    expectedWKC = (group->outputsWKC * 2) + group->inputsWKC;
    printf("✓ PDO映射完成\n");
    printf("  输出: %d 字节, 输入: %d 字节\n", group->Obytes, group->Ibytes);
    printf("  期望 WKC: %d\n\n", expectedWKC);
    
    printf("Step 4: 配置分布式时钟...\n");
    ecx_configdc(&ctx);
    printf("✓ 分布式时钟配置完成\n\n");
    return 0;
}

/* 初始化电机结构 */
static void init_motors(void)
{
    printf("Step 5: 初始化电机结构...\n");
    motor_count = 0;
    
    int max_slaves = (ctx.slavecount > MAX_SLAVES) ? MAX_SLAVES : ctx.slavecount;
    for (int i = 1; i <= max_slaves; i++) {
        ec_slavet *slave = &ctx.slavelist[i];
        
        motors[motor_count].slave_num = i;
        motors[motor_count].inputs = ctx.slavelist[i].inputs;
        motors[motor_count].outputs = ctx.slavelist[i].outputs;
        motors[motor_count].input_size = slave->Ibytes;
        motors[motor_count].output_size = (slave->Obits + 7) / 8;
        
        detect_pdo_offsets(&motors[motor_count]);
        
        motors[motor_count].cia402_state = STATE_INIT;
        motors[motor_count].enabled = 0;
        motors[motor_count].fault = 0;
        motors[motor_count].target_torque = 0;
        motors[motor_count].mode_of_operation = MODE_PROFILE_TORQUE;
        
        printf("从站 %d: 输入=%d字节, 输出=%d字节\n", i, 
               motors[motor_count].input_size, motors[motor_count].output_size);
        
        motor_count++;
    }
    
    printf("✓ 共初始化 %d 个电机\n\n", motor_count);
}

/* 切换到OPERATIONAL状态 */
static int switch_to_operational_state(void)
{
    printf("Step 6: 切换到OPERATIONAL状态...\n");
    
    /* 首先切换到SAFE_OP状态 */
    int max_slaves = (ctx.slavecount > MAX_SLAVES) ? MAX_SLAVES : ctx.slavecount;
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        ctx.slavelist[i].state = EC_STATE_SAFE_OP;
        ecx_writestate(&ctx, i);
    }
    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
    ecx_readstate(&ctx);
    usleep(100000);
    printf("✓ 已进入 SAFE_OP 状态\n\n");
    
    /* 然后切换到OPERATIONAL状态 */
    printf("Step 7: 切换到 OPERATIONAL 状态...\n");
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
        printf("错误: 未能进入 OPERATIONAL 状态\n");
        ecx_readstate(&ctx);
        for (int i = 1; i <= ctx.slavecount; i++) {
            if (ctx.slavelist[i].state != EC_STATE_OPERATIONAL) {
                printf("  从站 %d 状态: 0x%02X 状态码: 0x%04X\n",
                       i, ctx.slavelist[i].state, ctx.slavelist[i].ALstatuscode);
            }
        }
        return -1;
    }
    printf("✓ 已进入 OPERATIONAL 状态\n\n");
    return 0;
}

/* ========================= 信号处理 ========================= */

static void sigint_handler(int sig)
{
    (void)sig;
    stop_program = 1;
    fprintf(stderr, "\n收到中断信号，正在关闭...\n");
    fflush(stderr);
}

/* ========================= 命令处理函数 ========================= */

static void print_help(void)
{
    printf("\n");
    printf("═══════════════════════════════════════════════════════\n");
    printf("                   命令帮助\n");
    printf("═══════════════════════════════════════════════════════\n");
    printf("  torque <motor_id> <torque>  - 设置电机目标力矩\n");
    printf("                               例: torque 1 100  (电机1设置力矩100)\n");
    printf("  torqueall <torque>          - 所有电机同时设置相同力矩\n");
    printf("                               例: torqueall 50  (所有电机设置力矩50)\n");
    printf("  status                      - 显示当前所有电机状态\n");
    printf("  help                        - 显示此帮助信息\n");
    printf("  quit                        - 退出程序\n");
    printf("═══════════════════════════════════════════════════════\n");
    printf("\n");
}

static void print_status(void)
{
    printf("\n");
    printf("═══════════════════════════════════════════════════════\n");
    printf("                  电机状态\n");
    printf("═══════════════════════════════════════════════════════\n");
    for (int i = 0; i < motor_count; i++) {
        printf("电机 %d:\n", motors[i].slave_num);
        printf("  目标力矩: %d\n", motors[i].target_torque);
        printf("  实际力矩: %d\n", motors[i].actual_torque);
        printf("  力矩差值: %d\n", motors[i].target_torque - motors[i].actual_torque);
        printf("  实际位置: %d\n", motors[i].actual_position);
        printf("  状态字: 0x%04X\n", motors[i].status_word);
        printf("  模式显示值: %d", motors[i].mode_display);
        if (motors[i].mode_display == MODE_PROFILE_TORQUE) {
            printf(" (Profile Torque) ✓\n");
        } else {
            printf(" (期望=4) ✗\n");
        }
        printf("  CiA-402状态: %d", motors[i].cia402_state);
        if (motors[i].cia402_state == STATE_OPERATION_ENABLED) {
            printf(" (已使能) ✓");
        }
        printf("\n");
        if (i < motor_count - 1) printf("\n");
    }
    printf("═══════════════════════════════════════════════════════\n");
    printf("\n");
    printf("> ");
    fflush(stdout);
}

static void* command_thread(void *arg)
{
    char line[256];
    char cmd[64];
    int motor_id;
    int16_t torque;
    
    (void)arg;
    
    print_help();
    printf("> ");
    fflush(stdout);
    
    while (!stop_program) {
        if (fgets(line, sizeof(line), stdin) == NULL) {
            if (stop_program) break;
            continue;
        }
        
        /* 移除换行符 */
        size_t len = strlen(line);
        if (len > 0 && line[len-1] == '\n') {
            line[len-1] = '\0';
        }
        
        if (strlen(line) == 0) {
            printf("> ");
            fflush(stdout);
            continue;
        }
        
        if (sscanf(line, "%s", cmd) != 1) {
            printf("> ");
            fflush(stdout);
            continue;
        }
        
        pthread_mutex_lock(&cmd_mutex);
        
        if (strcmp(cmd, "torque") == 0) {
            if (sscanf(line, "%s %d %hd", cmd, &motor_id, &torque) == 3) {
                if (motor_id >= 1 && motor_id <= motor_count) {
                    int idx = motor_id - 1;
                    motors[idx].target_torque = torque;
                    printf("✓ 设置电机 %d 目标力矩: %d\n", motor_id, torque);
                } else {
                    printf("错误: 电机ID必须在1-%d之间\n", motor_count);
                }
            } else {
                printf("错误: 用法 - torque <motor_id> <torque>\n");
            }
        }
        else if (strcmp(cmd, "torqueall") == 0) {
            if (sscanf(line, "%s %hd", cmd, &torque) == 2) {
                for (int i = 0; i < motor_count; i++) {
                    motors[i].target_torque = torque;
                }
                printf("✓ 设置所有电机目标力矩: %d\n", torque);
            } else {
                printf("错误: 用法 - torqueall <torque>\n");
            }
        }
        else if (strcmp(cmd, "status") == 0) {
            print_status();
        }
        else if (strcmp(cmd, "help") == 0) {
            print_help();
        }
        else if (strcmp(cmd, "quit") == 0 || strcmp(cmd, "exit") == 0) {
            stop_program = 1;
            printf("退出程序...\n");
            fflush(stdout);
            pthread_mutex_unlock(&cmd_mutex);
            break;
        }
        else {
            printf("未知命令: %s (输入 'help' 查看帮助)\n", cmd);
        }
        
        pthread_mutex_unlock(&cmd_mutex);
        printf("> ");
        fflush(stdout);
    }
    
    return NULL;
}

/* ========================= 主控制循环 ========================= */

static void run_control_loop(void)
{
    int cycle_count = 0;
    double time = 0.0;
    pthread_t cmd_thread;
    
    printf("========================================\n");
    printf("开始主循环（最多支持%d个电机）\n", MAX_SLAVES);
    printf("使用0x1605 RxPdo（包含Mode of Operation和Target Torque）\n");
    printf("通过终端命令单独控制每个电机的目标力矩\n");
    printf("按 Ctrl+C 退出程序\n");
    printf("========================================\n\n");
    
    /* 启动命令输入线程 */
    if (pthread_create(&cmd_thread, NULL, command_thread, NULL) != 0) {
        printf("错误: 无法创建命令线程\n");
        return;
    }
    
    while (!stop_program) {
        ecx_send_processdata(&ctx);
        wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        cycle_count++;
        
        if (stop_program) {
            break;
        }
        
        if (wkc >= expectedWKC) {
            /* 处理所有电机 */
            for (int i = 0; i < motor_count; i++) {
                update_motor_status(&motors[i]);
                
                /* 在READY_TO_SWITCH_ON或更早状态就设置模式和参数（只设置一次） */
                if ((motors[i].cia402_state == STATE_READY_TO_SWITCH_ON ||
                     motors[i].cia402_state == STATE_SWITCHED_ON ||
                     motors[i].cia402_state == STATE_OPERATION_ENABLED) && 
                    !motor_enabled_safe[motors[i].slave_num]) {
                    /* 提前设置模式为Profile Torque（在使能前设置） */
                    set_motor_mode_pdo(&motors[i], MODE_PROFILE_TORQUE);
                    /* 设置最大力矩限制 */
                    set_max_torque_pdo(&motors[i], MAX_TORQUE);
                    /* 通过SDO设置Max Motor Speed（Profile Torque模式需要速度限制） */
                    static int speed_set[EC_MAXSLAVE] = {0};
                    if (!speed_set[motors[i].slave_num]) {
                        set_max_motor_speed_sdo(motors[i].slave_num, MAX_MOTOR_SPEED);
                        speed_set[motors[i].slave_num] = 1;
                    }
                }
                
                enable_motor(&motors[i]);
                
                /* 标记已使能（只标记一次） */
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED && !motor_enabled_safe[motors[i].slave_num]) {
                    motor_enabled_safe[motors[i].slave_num] = 1;
                }
                
                /* 只在首次使能时打印消息 */
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED && 
                    motor_enabled_safe[motors[i].slave_num] && 
                    !motor_enabled_printed[motors[i].slave_num]) {
                    motor_enabled_printed[motors[i].slave_num] = 1;
                    
                    /* 通过SDO读取实际的Mode of Operation（0x6060）来验证 */
                    int8_t actual_mode = 0;
                    int mode_size = sizeof(int8_t);
                    int wkc_mode_read = ecx_SDOread(&ctx, motors[i].slave_num, OBJ_MODE_OF_OP, 0x00, FALSE,
                                                     &mode_size, &actual_mode, EC_TIMEOUTRXM);
                    if (wkc_mode_read <= 0) {
                        actual_mode = -1;  // 标记读取失败
                    }
                    
                    const char *mode_name = (motors[i].mode_display == MODE_PROFILE_TORQUE) ? 
                        "Profile Torque" : "Unknown";
                    printf("✓ 电机%d已使能，模式显示=%d (PDO), 模式实际=%d (SDO), (%s)，状态字=0x%04X，最大力矩限制=%d\n", 
                           motors[i].slave_num, motors[i].mode_display, actual_mode, mode_name, 
                           motors[i].status_word, MAX_TORQUE);
                    if (motors[i].mode_display != MODE_PROFILE_TORQUE || actual_mode != MODE_PROFILE_TORQUE) {
                        printf("⚠️  警告: 电机%d模式不一致 - 显示值=%d, 实际值=%d，期望=4\n", 
                               motors[i].slave_num, motors[i].mode_display, actual_mode);
                        if (actual_mode != MODE_PROFILE_TORQUE) {
                            printf("⚠️  尝试重新通过SDO设置模式...\n");
                            int8_t mode_torque = MODE_PROFILE_TORQUE;
                            int wkc_mode_set = ecx_SDOwrite(&ctx, motors[i].slave_num, OBJ_MODE_OF_OP, 0x00, FALSE,
                                                             sizeof(int8_t), &mode_torque, EC_TIMEOUTRXM);
                            if (wkc_mode_set > 0) {
                                printf("✓ 重新设置模式成功\n");
                            } else {
                                printf("✗ 重新设置模式失败\n");
                            }
                        }
                    }
                }
                
                /* 在OPERATION_ENABLED状态下通过PDO设置目标力矩 */
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED && motor_enabled_safe[motors[i].slave_num]) {
                    pthread_mutex_lock(&cmd_mutex);
                    int16_t target_torque = motors[i].target_torque;
                    pthread_mutex_unlock(&cmd_mutex);
                    
                    /* 检查模式显示值是否真的是4（Profile Torque） */
                    if (motors[i].mode_display != MODE_PROFILE_TORQUE && cycle_count % 4000 == 0) {
                        printf("[警告] 电机%d模式显示值=%d，期望=4，可能模式未正确设置\n", 
                               motors[i].slave_num, motors[i].mode_display);
                    }
                    
                    /* 持续发送力矩命令和模式（确保PDO数据持续更新） */
                    set_target_torque_pdo(&motors[i], target_torque);
                    set_motor_mode_pdo(&motors[i], MODE_PROFILE_TORQUE);
                    set_max_torque_pdo(&motors[i], MAX_TORQUE);
                    /* 保持控制字 */
                    write_u16(motors[i].outputs, motors[i].offset_control_word, CW_ENABLE_OPERATION);
                    
                    /* 调试：检查写入的值（仅在首次或变化时打印） */
                    static int16_t last_sent_torque[EC_MAXSLAVE] = {0};
                    if (target_torque != last_sent_torque[motors[i].slave_num] && cycle_count % 200 == 0) {
                        int16_t read_back = read_s16(motors[i].outputs, motors[i].offset_target_torque);
                        uint8_t read_mode = read_u8(motors[i].outputs, motors[i].offset_mode_of_op);
                        printf("[调试] 电机%d: 写入力矩=%d, 读回力矩=%d, 写入模式=%d, 读回模式=%d\n",
                               motors[i].slave_num, target_torque, read_back, MODE_PROFILE_TORQUE, read_mode);
                        last_sent_torque[motors[i].slave_num] = target_torque;
                    }
                } else if (motors[i].cia402_state != STATE_OPERATION_ENABLED && cycle_count % 2000 == 0) {
                    /* 如果电机未使能，每1秒输出一次调试信息 */
                    printf("[调试] 电机%d未使能: 状态=%d, 状态字=0x%04X, 模式显示=%d\n", 
                           motors[i].slave_num, motors[i].cia402_state, 
                           motors[i].status_word, motors[i].mode_display);
                }
            }
            
            /* 每2秒输出一次状态（减少输出频率） */
            if (cycle_count % 4000 == 0) {
                pthread_mutex_lock(&cmd_mutex);
                printf("\n[%.1fs] ", time);
                for (int i = 0; i < motor_count; i++) {
                    const char *enabled_mark = (motors[i].cia402_state == STATE_OPERATION_ENABLED) ? "✓" : "✗";
                    
                    /* 计算位置变化率（速度） */
                    double speed = 0.0;
                    if (last_position_time[i] > 0 && time > last_position_time[i]) {
                        double dt = time - last_position_time[i];
                        int32_t dp = motors[i].actual_position - last_position[i];
                        speed = dp / dt;  // counts/s
                    }
                    last_position[i] = motors[i].actual_position;
                    last_position_time[i] = time;
                    
                    printf("M%d:%s力矩=%d/%d 位置=%d 速度=%.1f 模式=%d  ", 
                           motors[i].slave_num,
                           enabled_mark,
                           motors[i].actual_torque,
                           motors[i].target_torque,
                           motors[i].actual_position,
                           speed,
                           motors[i].mode_display);
                }
                printf("\n");
                pthread_mutex_unlock(&cmd_mutex);
                fflush(stdout);
            }
            
            time += CYCLE_TIME_US / 1000000.0;
        }
        
        if (!stop_program) {
            usleep(CYCLE_TIME_US);
        }
    }
    
    /* 等待命令线程结束 */
    if (!stop_program) {
        stop_program = 1;
    }
    pthread_join(cmd_thread, NULL);
}

/* ========================= 主程序 ========================= */

int main(int argc, char *argv[])
{
    signal(SIGINT, sigint_handler);
    
    if (argc < 2) {
        printf("Usage: %s <ifname>\n", argv[0]);
        return -1;
    }
    
    printf("========================================\n");
    printf("SOEM SEA 多电机力矩控制示例（最多%d个电机）\n", MAX_SLAVES);
    printf("使用0x1605 RxPdo（包含Mode of Operation）\n");
    printf("每个电机独立控制目标力矩\n");
    printf("========================================\n\n");
    
    if (init_ethercat(argv[1]) != 0) {
        return -1;
    }
    
    init_motors();
    
    if (switch_to_operational_state() != 0) {
        return -1;
    }
    
    printf("等待系统稳定（3秒）...\n");
    usleep(3000000);
    
    run_control_loop();
    
    /* 关闭 */
    printf("\n正在关闭...\n");
    for (int i = 0; i < motor_count; i++) {
        if (motors[i].outputs) {
            write_u16(motors[i].outputs, motors[i].offset_control_word, CW_DISABLE_VOLTAGE);
        }
    }
    ecx_send_processdata(&ctx);
    usleep(100000);
    
    ctx.slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(&ctx, 0);
    ecx_statecheck(&ctx, 0, EC_STATE_INIT, EC_TIMEOUTSTATE);
    ecx_close(&ctx);
    
    printf("✓ 程序结束\n");
    return 0;
}
