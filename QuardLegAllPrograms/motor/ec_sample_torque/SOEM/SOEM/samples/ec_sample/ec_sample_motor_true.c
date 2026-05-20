/*
 * ec_sample_motor_true.c
 * 
 * 基于 SOEM 的 CiA-402 电机控制示例
 * 
 * 功能：
 * 1. 使用标准的 SOEM 初始化流程（不修改 PDO mapping）
 * 2. 实现完整的 CiA-402 状态机
 * 3. 进入力矩控制模式（Profile Torque Mode）
 * 4. 实时读取电机位置、力矩、状态字等参数
 * 5. 发送目标力矩和控制字
 * 
 * PDO 映射配置（根据 SEA.xml ESI 文件和实际 slaveinfo 输出）：
 * - TxPdo (输入，从站→主站) 0x1A02, SM3, 地址 0x1180, 长度 10 字节 (80 bits):
 *     Position actual value (0x6064:0) @ offset 0 (4 bytes)
 *     Torque actual value (0x6077:0) @ offset 4 (2 bytes)
 *     Status word (0x6041:0) @ offset 6 (2 bytes)
 *     Mode of operation display (0x6061:0) @ offset 8 (1 byte)
 * - RxPdo (输出，主站→从站) 0x1600, SM2, 地址 0x1100, 长度 10 字节 (80 bits):
 *     Target Position (0x607A:0) @ offset 0 (4 bytes)
 *     Digital Outputs (0x60FE:1) @ offset 4 (4 bytes)
 *     Control word (0x6040:0) @ offset 8 (2 bytes)
 * - 注意：Mode of Operation (0x6060) 不在 PDO 中，需通过 SDO 访问
 * 
 * 编译：
 * gcc -o ec_sample_motor_true ec_sample_motor_true.c -I../../include -L../../build -lsoem -lm
 * 
 * 使用：
 * sudo ./ec_sample_motor_true enp2s0
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <signal.h>
#include <stdint.h>
#include <math.h>
#include <inttypes.h>

#include "soem/soem.h"
#include "soem_utlity.h"

/* ========================= 常量定义 ========================= */

#define EC_TIMEOUTMON 500
#define CYCLE_TIME_US 500  // 500us 周期

/* CiA-402 对象索引 */
#define OBJ_CONTROL_WORD     0x6040
#define OBJ_STATUS_WORD      0x6041
#define OBJ_MODE_OF_OP       0x6060
#define OBJ_MODE_OF_OP_DISP  0x6061
#define OBJ_ACTUAL_POS       0x6064
#define OBJ_TARGET_POS       0x607A
#define OBJ_TARGET_TORQUE    0x6071  // Target Torque
#define OBJ_TORQUE_ACTUAL    0x6077  // Torque Actual Value
#define OBJ_PROFILE_VELOCITY 0x6081  // Profile Velocity
#define OBJ_PROFILE_ACCEL    0x6083  // Profile Acceleration
#define OBJ_PROFILE_DECEL    0x6084  // Profile Deceleration

/* CiA-402 模式 */
#define MODE_PROFILE_POSITION  1
#define MODE_PROFILE_VELOCITY  3
#define MODE_PROFILE_TORQUE    4  // Profile Torque
#define MODE_CSP               8  // Cyclic Synchronous Position
#define MODE_CSV               9  // Cyclic Synchronous Velocity
#define MODE_CST              10  // Cyclic Synchronous Torque

/* CiA-402 控制字 */
#define CW_SHUTDOWN           0x0006
#define CW_SWITCH_ON          0x0007
#define CW_DISABLE_VOLTAGE    0x0000
#define CW_QUICK_STOP         0x0002
#define CW_DISABLE_OPERATION  0x0007
#define CW_ENABLE_OPERATION   0x000F
#define CW_NEW_SETPOINT       0x001F  /* 使能操作 + 新设定点（bit 4） */
#define CW_FAULT_RESET        0x0080

/* CiA-402 状态字位掩码 */
#define STATUS_READY_TO_SWITCH_ON  0x0040
#define STATUS_SWITCHED_ON         0x0021
#define STATUS_OPERATION_ENABLED   0x0237
#define STATUS_FAULT               0x0008
#define STATUS_VOLTAGE_ENABLED     0x001F
#define STATUS_QUICK_STOP          0x0017
#define STATUS_SWITCH_ON_DISABLED  0x0040

/* ========================= 全局变量 ========================= */

static uint8 IOmap[4096];
static int expectedWKC;
static volatile int wkc;
static volatile int stop_program = 0;
static ecx_contextt ctx;

/* 电机数据结构 */
typedef struct {
    int slave_num;              // 从站编号
    uint8_t *inputs;            // 输入 PDO 指针
    uint8_t *outputs;           // 输出 PDO 指针
    int input_size;              // 输入 PDO 大小（字节）
    int output_size;             // 输出 PDO 大小（字节）
    
    /* PDO 偏移（字节） - 需要根据实际 PDO mapping 调整 */
    int offset_status_word;     // 状态字偏移
    int offset_actual_pos;       // 实际位置偏移
    int offset_actual_torque;    // 实际力矩值偏移
    int offset_mode_disp;        // 模式显示偏移
    
    int offset_control_word;     // 控制字偏移
    int offset_mode_of_op;       // 模式设置偏移
    int offset_target_pos;       // 目标位置偏移
    
    /* 状态 */
    uint16_t status_word;
    int32_t actual_position;
    int16_t actual_torque;      // 实际力矩值
    int8_t mode_display;
    uint16_t control_word;
    int8_t mode_of_operation;
    int32_t target_position;
    int16_t target_torque;      // 目标力矩值
    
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
    
    int enabled;                 // 是否已使能
    int fault;                   // 是否有故障
    int fault_reset_count;       // 故障复位计数器
} motor_t;

static motor_t motors[EC_MAXSLAVE];
static int motor_count = 0;
static int32_t last_positions[EC_MAXSLAVE] = {0};  // 用于跟踪位置变化
static int32_t last_cycle_positions[EC_MAXSLAVE] = {0};  // 上一周期的位置（用于速度检测）
static int last_cycle_positions_valid[EC_MAXSLAVE] = {0};  // 标记上一周期位置是否有效（0=无效，1=有效）
static int motor_enabled_safe[EC_MAXSLAVE] = {0};  // 安全使能标志（0=安全，1=已使能）
static int use_position_mode = 1;  // 1=使用CSP位置模式（模式8），0=使用Profile Position模式（模式1）
static int safe_mode_only = 0;  // 1=仅监控模式（不控制电机），0=正常控制模式

/* 力矩控制相关变量 */
static const int16_t TARGET_TORQUE = 0;  // 目标力矩：0（测试力矩控制是否有效）

/* ========================= 辅助函数 ========================= */

/* 从 PDO 读取数据（小端序，EtherCAT 标准） */
static inline int32_t read_s32(uint8_t *data, int offset)
{
    if (offset < 0 || data == NULL) return 0;
    /* 直接读取，EtherCAT 使用小端序 */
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
    /* 直接读取，EtherCAT 使用小端序 */
    int16_t *ptr = (int16_t *)(data + offset);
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

static inline void write_u8(uint8_t *data, int offset, uint8_t value)
{
    if (offset < 0 || data == NULL) return;
    data[offset] = value;
}

/* 自动检测 PDO 偏移（根据 SEA.xml ESI 文件配置和实际 slaveinfo 输出） */
static void detect_pdo_offsets(motor_t *motor)
{
    /* 根据 SEA.xml ESI 文件配置，使用 0x1A02 TxPdo（包含力矩值）：
     * 
     * TxPdo (输入，从站→主站) 0x1A02, SM3, 地址 0x1180, 长度 10 字节 (80 bits):
     *   - 0x6064:0 (Position actual value) - 32 bits @ offset 0 (4 bytes)
     *   - 0x6077:0 (Torque actual value) - 16 bits @ offset 4 (2 bytes)
     *   - 0x6041:0 (Status word) - 16 bits @ offset 6 (2 bytes)
     *   - 0x6061:0 (Mode of operation display) - 8 bits @ offset 8 (1 byte)
     *   - 填充 - 8 bits @ offset 9 (1 byte)
     * 总大小：10 字节 (80 bits)
     * 
     * RxPdo (输出，主站→从站) 0x1600, SM2, 地址 0x1100, 长度 10 字节 (80 bits):
     *   - 0x607A:0 (Target Position) - 32 bits @ offset 0 (4 bytes)
     *   - 0x60FE:1 (Digital Outputs) - 32 bits @ offset 4 (4 bytes)
     *   - 0x6040:0 (Control word) - 16 bits @ offset 8 (2 bytes)
     * 总大小：10 字节 (80 bits)
     * 
     * 注意：Mode of Operation (0x6060) 不在 PDO 中，需要通过 SDO 访问。
     */
    motor->offset_actual_pos = 0;       // Actual position 在输入 PDO 的第 0 字节
    motor->offset_actual_torque = 4;    // Actual torque 在输入 PDO 的第 4 字节
    motor->offset_status_word = 6;      // Status word 在输入 PDO 的第 6 字节
    motor->offset_mode_disp = 8;        // Mode Display 在输入 PDO 的第 8 字节
    
    motor->offset_target_pos = 0;       // Target position 在输出 PDO 的第 0 字节
    motor->offset_control_word = 8;     // Control word 在输出 PDO 的第 8 字节
    motor->offset_mode_of_op = -1;      // Mode of Operation 不在 PDO 中，需要通过 SDO 写入
    
    /* 验证 PDO 大小是否匹配 */
    if (motor->input_size != 10) {
        printf("⚠️  警告: 从站 %d 输入 PDO 大小 (%d 字节) 与预期 (10 字节) 不匹配\n",
               motor->slave_num, motor->input_size);
    }
    if (motor->output_size != 10) {
        printf("⚠️  警告: 从站 %d 输出 PDO 大小 (%d 字节) 与预期 (10 字节) 不匹配\n",
               motor->slave_num, motor->output_size);
    }
    
    printf("从站 %d: 使用 SEA.xml 配置的 PDO 偏移（TxPdo 0x1A02，包含力矩值）\n", motor->slave_num);
    printf("  输入 (TxPdo 0x1A02, SM3): 大小=%d字节, ActualPos@%d, ActualTorque@%d, StatusWord@%d, ModeDisp@%d\n",
           motor->input_size, motor->offset_actual_pos, motor->offset_actual_torque, 
           motor->offset_status_word, motor->offset_mode_disp);
    printf("  输出 (RxPdo 0x1600, SM2): 大小=%d字节, TargetPos@%d, DigitalOutputs@4, ControlWord@%d\n",
           motor->output_size, motor->offset_target_pos, motor->offset_control_word);
    printf("  注意: Mode of Operation (0x6060) 需通过 SDO 访问\n");
}

/* 初始化电机结构 */
static int init_motor(int slave_num)
{
    if (slave_num < 1 || slave_num > ctx.slavecount) return -1;
    
    motor_t *motor = &motors[motor_count];
    ec_slavet *slave = &ctx.slavelist[slave_num];
    
    memset(motor, 0, sizeof(motor_t));
    motor->slave_num = slave_num;
    motor->inputs = slave->inputs;
    motor->outputs = slave->outputs;
    motor->input_size = slave->Ibytes;
    /* Obits 是位数，需要转换为字节数（向上取整） */
    motor->output_size = (slave->Obits + 7) / 8;
    
    /* 打印从站基本信息 */
    printf("从站 %d 信息:\n", slave_num);
    printf("  名称: %s\n", slave->name);
    printf("  制造商 ID: 0x%08X, 产品 ID: 0x%08X, 版本: 0x%08X\n",
           slave->eep_man, slave->eep_id, slave->eep_rev);
    printf("  输入 PDO: %d 字节 (%d bits), 输出 PDO: %d 字节 (%d bits)\n",
           motor->input_size, slave->Ibits, motor->output_size, slave->Obits);
    printf("  状态: 0x%02X, 配置地址: 0x%04X\n", slave->state, slave->configadr);
    
    /* 检测 PDO 偏移 */
    detect_pdo_offsets(motor);
    
    motor->cia402_state = STATE_INIT;
    motor->enabled = 0;
    motor->fault = 0;
    motor->fault_reset_count = 0;
    motor->actual_torque = 0;
    motor->target_torque = 0;
    motor->target_position = 0;
    
    motor_count++;
    return 0;
}

/* 更新电机状态（从 PDO 读取，包括实际力矩值） */
static void update_motor_status(motor_t *motor)
{
    if (!motor || !motor->inputs) return;
    
    motor->status_word = read_u16(motor->inputs, motor->offset_status_word);
    motor->actual_position = read_s32(motor->inputs, motor->offset_actual_pos);
    
    /* 从 PDO 直接读取实际力矩值（使用 0x1A02 TxPdo） */
    motor->actual_torque = read_s16(motor->inputs, motor->offset_actual_torque);
    
    /* 从 PDO 直接读取 Mode Display（使用 0x1A02 TxPdo） */
    motor->mode_display = read_u8(motor->inputs, motor->offset_mode_disp);
    
    /* 更新 CiA-402 状态机状态
     * 状态字位定义（bit 0-6）：
     * bit 0: Ready to switch on
     * bit 1: Switched on
     * bit 2: Operation enabled
     * bit 3: Fault
     * bit 4: Voltage enabled
     * bit 5: Quick stop
     * bit 6: Switch on disabled
     */
    if (motor->status_word & 0x0008) {
        /* bit 3 = 1: Fault */
        motor->cia402_state = STATE_FAULT;
        motor->fault = 1;
    } else if ((motor->status_word & 0x004F) == 0x0000) {
        /* bit[0:6] = 000 0000: Not ready to switch on */
        motor->cia402_state = STATE_NOT_READY;
    } else if ((motor->status_word & 0x004F) == 0x0040) {
        /* bit[0:6] = 100 0000: Switch on disabled */
        motor->cia402_state = STATE_SWITCH_ON_DISABLED;
    } else if ((motor->status_word & 0x006F) == 0x0021) {
        /* bit[0:6] = 001 0001: Switched on */
        motor->cia402_state = STATE_SWITCHED_ON;
    } else if ((motor->status_word & 0x006F) == 0x0023) {
        /* bit[0:6] = 001 0011: Ready to switch on */
        motor->cia402_state = STATE_READY_TO_SWITCH_ON;
    } else if ((motor->status_word & 0x006F) == 0x0027) {
        /* bit[0:6] = 001 0111: Operation enabled */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->enabled = 1;
    } else if ((motor->status_word & 0x006F) == 0x0037) {
        /* bit[0:6] = 011 0111: Operation enabled (完全使能) */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->enabled = 1;
    } else if ((motor->status_word & 0x027F) == 0x0237) {
        /* bit[0:6] = 010 0111: Operation enabled (另一种状态) */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->enabled = 1;
    } else {
        /* 其他状态，尝试判断是否为 OPERATION_ENABLED */
        if ((motor->status_word & 0x006F) >= 0x0027) {
            /* bit[0:6] >= 001 0111，可能是 OPERATION_ENABLED 的变体 */
            motor->cia402_state = STATE_OPERATION_ENABLED;
            motor->enabled = 1;
        } else {
            /* 默认认为是 SWITCHED_ON */
            motor->cia402_state = STATE_SWITCHED_ON;
        }
    }
}

/* CiA-402 状态机：使能电机 */
static void enable_motor(motor_t *motor)
{
    if (!motor || !motor->outputs) return;
    
    /* 安全模式：不执行任何控制命令，只更新状态 */
    if (safe_mode_only) {
        update_motor_status(motor);
        return;
    }
    
    update_motor_status(motor);
    
    switch (motor->cia402_state) {
        case STATE_FAULT:
            /* 故障状态：完全禁用电机，停止所有运动 */
            if (!motor->fault) {
                /* 第一次检测到故障：立即禁用电机，停止所有输出 */
                motor->fault = 1;
                motor->fault_reset_count = 0;
                motor->enabled = 0;  // 标记为未使能
                /* 发送禁用电压命令，停止电机 */
                write_u16(motor->outputs, motor->offset_control_word, CW_DISABLE_VOLTAGE);
                /* 设置目标位置为当前位置，防止电机继续运动 */
                write_s32(motor->outputs, motor->offset_target_pos, motor->actual_position);
                printf("[从站%d] ⚠️  检测到故障（状态字=0x%04X），立即禁用电机\n", 
                       motor->slave_num, motor->status_word);
            } else {
                /* 持续处于故障状态：保持禁用，每100个周期尝试一次复位 */
                motor->fault_reset_count++;
                uint16_t cw = 0;
                if (motor->fault_reset_count % 100 == 0) {
                    /* 每100个周期尝试复位一次（不频繁复位，避免重复触发故障） */
                    cw = 0x0080; /* 故障复位位（bit 7） */
                } else if (motor->fault_reset_count % 100 == 20) {
                    /* 复位后等待20个周期，清除复位位，回到 Shutdown */
                    cw = 0x0006;
                } else if (motor->fault_reset_count % 100 > 20) {
                    /* 复位后保持Shutdown状态，等待状态变化 */
                    cw = 0x0006;
                } else {
                    /* 复位过程中保持复位位 */
                    cw = 0x0080;
                }
                /* 发送控制字（复位或Shutdown） */
                write_u16(motor->outputs, motor->offset_control_word, cw);
                /* 持续设置目标位置为当前位置，防止电机继续运动 */
                write_s32(motor->outputs, motor->offset_target_pos, motor->actual_position);
            }
            /* 在故障状态下，不发送目标位置，避免进一步触发故障 */
            break;
            
        case STATE_SWITCH_ON_DISABLED:
            /* Shutdown -> Ready to Switch On */
            write_u16(motor->outputs, motor->offset_control_word, CW_SHUTDOWN);
            motor->fault = 0; /* 清除故障标志 */
            break;
            
        case STATE_READY_TO_SWITCH_ON:
            /* Ready to Switch On -> Switched On */
            write_u16(motor->outputs, motor->offset_control_word, CW_SWITCH_ON);
            motor->fault = 0;
            break;
            
        case STATE_SWITCHED_ON:
            /* Switched On -> Operation Enabled */
            write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
            motor->fault = 0;
            break;
            
        case STATE_OPERATION_ENABLED:
            /* 已使能，保持使能状态
             * 注意：不在这里发送控制字，让 set_target_position 来处理新设定点命令
             * 这样可以避免覆盖新设定点命令
             */
            motor->fault = 0;
            motor->enabled = 1;
            /* 确保控制字至少是基本使能命令（0x000F） */
            uint16_t current_cw = read_u16(motor->outputs, motor->offset_control_word);
            if (current_cw == 0 || (current_cw & 0x000F) != 0x000F) {
                /* 控制字未设置或不是基本使能状态，设置基本使能命令 */
                write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
            }
            break;
            
        default:
            motor->fault = 0;
            break;
    }
}

/* 注意：Mode Display 和 Actual Torque 现在通过PDO直接读取，不再需要SDO */

/* 设置电机模式（通过SDO和PDO） */
static int set_motor_mode(motor_t *motor, int8_t mode)
{
    if (!motor) {
        printf("  [错误] set_motor_mode: motor 指针为空\n");
        return -1;
    }
    
    if (motor->slave_num < 1 || motor->slave_num > ctx.slavecount) {
        printf("  [错误] set_motor_mode: 从站编号 %d 无效（范围：1-%d）\n", 
               motor->slave_num, ctx.slavecount);
        return -1;
    }
    
    int ret = 0;
    int8_t mode_s8 = (int8_t)mode;
    int wkc;
    
    /* 方法1：通过SDO写入0x6060（更可靠） */
    /* 注意：ecx_SDOwrite 参数顺序：context, slave, index, subindex, CA, psize, p, timeout */
    wkc = ecx_SDOwrite(&ctx, motor->slave_num, OBJ_MODE_OF_OP, 0x00, FALSE, 
                       sizeof(int8_t), &mode_s8, EC_TIMEOUTRXM);
    if (wkc > 0) {
        printf("  从站 %d: SDO写入模式 %d 成功\n", motor->slave_num, mode);
    } else {
        printf("  从站 %d: SDO写入模式失败 (wkc=%d)，尝试PDO方式\n", motor->slave_num, wkc);
        ret = -1;
    }
    
    /* 注意：根据 SEA.xml，Mode of Operation (0x6060) 不在 PDO 映射中
     * 只能通过 SDO 写入，不能通过 PDO 写入
     */
    
    motor->mode_of_operation = mode;
    
    /* 验证模式是否设置成功（通过PDO读取0x6061 Mode Display） */
    usleep(10000);  // 等待10ms让模式生效
    /* 触发一次PDO读取以更新mode_display */
    update_motor_status(motor);
    if (motor->mode_display == mode) {
        printf("  从站 %d: 模式显示值 = %d (期望 = %d) ✓\n", 
               motor->slave_num, motor->mode_display, mode);
    } else {
        printf("  从站 %d: 模式显示值 = %d (期望 = %d) ✗ 不匹配！\n", 
               motor->slave_num, motor->mode_display, mode);
        printf("  [警告] 模式设置可能未生效！\n");
        ret = -1;
    }
    
    return ret;
}

/* 设置 Profile Velocity（通过 SDO） */
static int set_profile_velocity(motor_t *motor, uint32_t velocity)
{
    if (!motor || motor->slave_num < 1 || motor->slave_num > ctx.slavecount) {
        return -1;
    }
    
    uint32_t velocity_u32 = velocity;
    int wkc = ecx_SDOwrite(&ctx, motor->slave_num, OBJ_PROFILE_VELOCITY, 0x00, FALSE,
                           sizeof(uint32_t), &velocity_u32, EC_TIMEOUTRXM);
    if (wkc > 0) {
        printf("  从站 %d: 设置 Profile Velocity = %u counts/秒 成功\n", motor->slave_num, velocity);
        return 0;
    } else {
        printf("  从站 %d: 设置 Profile Velocity 失败 (wkc=%d)\n", motor->slave_num, wkc);
        return -1;
    }
}

/* 设置目标力矩（通过 SDO，因为默认 PDO 映射是位置模式） */
static void set_target_torque(motor_t *motor, int16_t torque)
{
    if (!motor || motor->slave_num < 1 || motor->slave_num > ctx.slavecount) return;
    
    /* 如果电机处于 FAULT 状态，不发送任何控制命令 */
    if (motor->cia402_state == STATE_FAULT) {
        motor->target_torque = torque;
        return;
    }
    
    /* 如果电机处于 OPERATION_ENABLED 状态 */
    if (motor->cia402_state == STATE_OPERATION_ENABLED) {
        /* 尝试通过 SDO 设置目标力矩值（即使模式设置失败也尝试） */
        int16_t torque_s16 = (int16_t)torque;
        int wkc = ecx_SDOwrite(&ctx, motor->slave_num, OBJ_TARGET_TORQUE, 0x00, FALSE,
                               sizeof(int16_t), &torque_s16, EC_TIMEOUTRXM);
        
        /* 更新目标力矩值用于显示（无论SDO是否成功） */
        motor->target_torque = torque;
        
        if (wkc > 0) {
            /* SDO写入成功 */
            /* 保持控制字为 Enable Operation */
            if (motor->outputs) {
                write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
            }
        } else {
            /* SDO写入失败，可能是模式不对或驱动器不支持，但至少更新了显示值 */
            static int warn_count = 0;
            if (warn_count++ < 3) {
                printf("[从站%d] ⚠️  警告: SDO写入目标力矩失败 (wkc=%d)，可能模式未设置成功\n", 
                       motor->slave_num, wkc);
            }
        }
    }
}

/* 设置目标位置（根据模式选择是否需要New Setpoint命令） */
static void set_target_position(motor_t *motor, int32_t position)
{
    if (!motor || !motor->outputs) return;
    
    static int32_t last_target_positions[EC_MAXSLAVE] = {0};
    static int setpoint_state[EC_MAXSLAVE] = {0};  // 0=正常(0x000F)，1=已清除等待设置，2=已设置(0x001F)
    
    /* 写入目标位置 */
    write_s32(motor->outputs, motor->offset_target_pos, position);
    motor->target_position = position;
    
    /* 如果电机处于 FAULT 状态，不发送任何控制命令 */
    if (motor->cia402_state == STATE_FAULT) {
        /* 故障状态：完全不发送控制命令，避免触发进一步故障 */
        /* 目标位置仅用于内部记录，不写入PDO */
        motor->target_position = position;
        return;
    }
    
    /* 如果电机处于 OPERATION_ENABLED 状态 */
    if (motor->cia402_state == STATE_OPERATION_ENABLED) {
        /* 根据模式选择控制策略 */
        if (motor->mode_of_operation == MODE_CSP) {
            /* CSP模式：不需要New Setpoint命令，目标位置变化会自动触发运动 */
            /* 只需要保持控制字为0x000F（Enable Operation） */
            write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
            last_target_positions[motor->slave_num] = position;
        } else if (motor->mode_of_operation == MODE_PROFILE_POSITION) {
            /* Profile Position模式：需要New Setpoint命令（bit 4上升沿触发） */
            int32_t target_diff = position - last_target_positions[motor->slave_num];
            int32_t abs_diff = (target_diff > 0) ? target_diff : -target_diff;
            
            /* 只要目标位置有变化就触发新设定点（阈值设为1，确保小幅变化也能触发） */
            const int32_t threshold = 1;  // 变化阈值
            
            if (abs_diff >= threshold) {
                /* 目标位置有变化，需要触发新设定点 */
                /* 简化逻辑：每个周期交替清除和设置bit 4，产生上升沿 */
                if (setpoint_state[motor->slave_num] == 0 || setpoint_state[motor->slave_num] == 2) {
                    /* 当前 bit 4 是 0 或 1，先清除它 */
                    write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
                    setpoint_state[motor->slave_num] = 1;  // 标记为已清除
                } else {
                    /* 上一个周期已清除，现在设置 bit 4（产生上升沿，触发新设定点） */
                    write_u16(motor->outputs, motor->offset_control_word, CW_NEW_SETPOINT);
                    setpoint_state[motor->slave_num] = 2;  // 标记为已设置
                    last_target_positions[motor->slave_num] = position;  // 更新上次目标位置
                }
            } else {
                /* 目标位置没有变化，保持当前控制字状态 */
                if (setpoint_state[motor->slave_num] == 2) {
                    /* 如果 bit 4 是 1，保持它（电机可能正在运动） */
                    write_u16(motor->outputs, motor->offset_control_word, CW_NEW_SETPOINT);
                } else {
                    /* 如果 bit 4 是 0，保持使能状态 */
                    write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
                }
            }
            
            /* 确保电机保持使能：如果状态字显示未完全使能，强制发送使能命令 */
            if (!(motor->status_word & 0x0004)) {
                /* bit 2 = 0，电机未使能，强制发送使能命令 */
                write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
                setpoint_state[motor->slave_num] = 0;  // 重置状态机
            }
        } else {
            /* 其他模式：保持基本使能状态 */
            write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
        }
    }
}

/* 打印电机状态 */
static void print_motor_status(motor_t *motor)
{
    const char *state_str[] = {
        "INIT", "NOT_READY", "SWITCH_ON_DISABLED", "READY_TO_SWITCH_ON",
        "SWITCHED_ON", "OPERATION_ENABLED", "FAULT"
    };
    
    /* Mode Display 现在通过PDO直接读取（在update_motor_status中） */
    int mode_disp = motor->mode_display;
    
    if (motor->mode_of_operation == MODE_CSP || motor->mode_of_operation == MODE_PROFILE_POSITION) {
        printf("从站 %d: 状态=%s(0x%04X) 位置=%d 目标=%d 误差=%d 模式=%d WKC=%d\n",
               motor->slave_num,
               state_str[motor->cia402_state],
               motor->status_word,
               motor->actual_position,
               motor->target_position,
               motor->target_position - motor->actual_position,
               mode_disp,
               wkc);
    } else {
        printf("从站 %d: 状态=%s(0x%04X) 位置=%d 目标=%d 模式=%d WKC=%d\n",
               motor->slave_num,
               state_str[motor->cia402_state],
               motor->status_word,
               motor->actual_position,
               motor->target_position,
               mode_disp,
               wkc);
    }
}

/* 打印电机详细状态（用于位置验证） */
static void print_motor_status_detailed(motor_t *motor, int32_t *last_positions)
{
    const char *state_str[] = {
        "INIT", "NOT_READY", "SWITCH_ON_DISABLED", "READY_TO_SWITCH_ON",
        "SWITCHED_ON", "OPERATION_ENABLED", "FAULT"
    };
    
    int32_t pos_diff = 0;
    if (last_positions) {
        pos_diff = motor->actual_position - last_positions[motor->slave_num];
    }
    
    /* 解析状态字的关键位 */
    int target_reached = (motor->status_word & 0x0400) ? 1 : 0;  // bit 10: Target reached
    int following_error = (motor->status_word & 0x1000) ? 1 : 0;  // bit 12: Following error
    int operation_mode_specific = (motor->status_word & 0x0800) ? 1 : 0;  // bit 11: Operation mode specific
    
    /* Mode Display 现在通过PDO直接读取（在update_motor_status中） */
    int mode_disp = motor->mode_display;
    
    if (motor->mode_of_operation == MODE_CSP || motor->mode_of_operation == MODE_PROFILE_POSITION) {
        /* 位置模式：显示位置信息 */
        printf("从站 %d: 状态=%s 实际位置=%d 目标位置=%d 误差=%d 模式=%d 状态字=0x%04X",
               motor->slave_num,
               state_str[motor->cia402_state],
               motor->actual_position,
               motor->target_position,
               motor->target_position - motor->actual_position,
               mode_disp,
               motor->status_word);
        
        /* 显示状态字的关键位信息 */
        if (operation_mode_specific) printf(" [模式特定]");
        
        /* 计算目标位置和实际位置的差值 */
        int32_t position_error = motor->target_position - motor->actual_position;
        if (position_error != 0) {
            printf(" 位置误差=%d", position_error);
        }
        printf("\n");
    } else {
        /* 位置模式：显示位置信息 */
        printf("从站 %d: 状态=%s 位置=%d (变化: %+d) 目标=%d 模式=%d 状态字=0x%04X",
               motor->slave_num,
               state_str[motor->cia402_state],
               motor->actual_position,
               pos_diff,
               motor->target_position,
               mode_disp,
               motor->status_word);
        
        /* 显示状态字的关键位信息 */
        if (target_reached) printf(" [目标到达]");
        if (following_error) printf(" [跟随误差]");
        if (operation_mode_specific) printf(" [模式特定]");
        
        /* 计算目标位置和实际位置的差值 */
        int32_t pos_error = motor->target_position - motor->actual_position;
        if (pos_error != 0) {
            printf(" 误差=%d", pos_error);
        }
        printf("\n");
    }
    
    if (last_positions) {
        last_positions[motor->slave_num] = motor->actual_position;
    }
}

/* ========================= 信号处理 ========================= */

void sigint_handler(int sig)
{
    (void)sig;
    stop_program = 1;
    printf("\n收到中断信号，正在关闭...\n");
}

/* ========================= 初始化与封装函数 ========================= */

static int setup_ethercat_interface(const char *ifname)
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
    printf("✓ 找到 %d 个从站\n\n", ctx.slavecount);
    
    printf("Step 3: 配置和映射 PDO（使用0x1A02 TxPdo包含力矩值）...\n");
    
    /* 强制配置0x1A02 TxPdo以包含力矩值（无论当前配置如何） */
    for (int i = 1; i <= ctx.slavecount; i++) {
        ec_slavet *slave = &ctx.slavelist[i];
        printf("  配置从站 %d 的 PDO 映射（使用0x1A02包含力矩值）...\n", i);
        
        /* 切换到 PRE_OP 状态进行 PDO 配置 */
        slave->state = EC_STATE_PRE_OP;
        ecx_writestate(&ctx, i);
        ecx_statecheck(&ctx, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE * 2);
        ecx_readstate(&ctx);
        usleep(200000);
        
        /* 尝试清空现有的PDO Assignment（某些从站可能不允许） */
        clear_pdo_assignments(&ctx, i, ECT_SDO_TXPDOASSIGN);
        clear_pdo_assignments(&ctx, i, ECT_SDO_RXPDOASSIGN);
        
        /* 配置 RxPDO 映射 (0x1600) */
        uint32_t rx_entries[3];
        rx_entries[0] = make_map_entry(0x607A, 0x00, 32);  // Target Position
        rx_entries[1] = make_map_entry(0x60FE, 0x01, 32);  // Digital Outputs
        rx_entries[2] = make_map_entry(0x6040, 0x00, 16);  // Control word
        write_pdo_mapping(&ctx, i, 0x1600, rx_entries, 3);
        
        /* 配置 TxPDO 映射 (0x1A02) - 包含力矩值 */
        uint32_t tx_entries[4];
        tx_entries[0] = make_map_entry(0x6064, 0x00, 32);  // Position actual value
        tx_entries[1] = make_map_entry(0x6077, 0x00, 16);  // Torque actual value
        tx_entries[2] = make_map_entry(0x6041, 0x00, 16);  // Status word
        tx_entries[3] = make_map_entry(0x6061, 0x00, 8);   // Mode of operation display
        write_pdo_mapping(&ctx, i, 0x1A02, tx_entries, 4);
        
        /* 配置 PDO Assignment */
        uint32_t rxpdo_list[] = { 0x1600 };
        uint32_t txpdo_list[] = { 0x1A02 };  // 使用 0x1A02 包含力矩值
        write_pdo_assignments(&ctx, i, ECT_SDO_RXPDOASSIGN, rxpdo_list, 1);
        write_pdo_assignments(&ctx, i, ECT_SDO_TXPDOASSIGN, txpdo_list, 1);
        
        printf("  ✓ 从站 %d PDO 配置完成（使用0x1A02 TxPdo）\n", i);
        
        /* 切换回 SAFE_OP 状态 */
        slave->state = EC_STATE_SAFE_OP;
        ecx_writestate(&ctx, i);
        ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
        ecx_readstate(&ctx);
        usleep(200000);
    }
    
    /* 重新扫描从站配置以更新 PDO 大小 */
    ecx_config_init(&ctx);
    
    group = &ctx.grouplist[0];
    ecx_config_map_group(&ctx, IOmap, 0);
    expectedWKC = (group->outputsWKC * 2) + group->inputsWKC;
    printf("✓ PDO 映射完成\n");
    printf("  输出: %d 字节 (%d bits), 输入: %d 字节 (%d bits)\n", 
           group->Obytes, group->Obytes * 8, group->Ibytes, group->Ibytes * 8);
    printf("  期望 WKC: %d\n", expectedWKC);
    
    /* 打印每个从站的 PDO 配置信息 */
    printf("\n  从站 PDO 配置详情:\n");
    for (int i = 1; i <= ctx.slavecount; i++) {
        ec_slavet *slave = &ctx.slavelist[i];
        printf("    从站 %d: 输入=%d字节(%dbits), 输出=%d字节(%dbits), 状态=0x%02X\n",
               i, slave->Ibytes, slave->Ibits, (slave->Obits + 7) / 8, slave->Obits, slave->state);
        /* 检查是否符合 SEA.xml 配置（10字节输入和输出） */
        if (slave->Ibytes == 10 && slave->Obits == 80) {
            printf("      ✓ 符合 SEA.xml 配置 (10字节输入, 80位输出)\n");
        } else {
            printf("      ⚠️  与预期配置不一致 (预期: 10字节输入, 80位输出)\n");
        }
    }
    printf("\n");
    
    printf("Step 4: 配置分布式时钟...\n");
    ecx_configdc(&ctx);
    printf("✓ 分布式时钟配置完成\n\n");
    return 0;
}

static void configure_mailbox_handlers(void)
{
    printf("Step 5: 添加邮箱处理器...\n");
    for (int i = 1; i <= ctx.slavecount; i++) {
        if (ctx.slavelist[i].CoEdetails > 0) {
            ecx_slavembxcyclic(&ctx, i);
            printf("  从站 %d 已添加到循环邮箱处理器\n", i);
        }
    }
    printf("✓ 邮箱处理器配置完成\n\n");
}

static void wait_for_slaves_safe_op(void)
{
    printf("Step 6: 等待从站进入 SAFE_OP 状态...\n");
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
}

static void initialize_motor_structures(void)
{
    printf("Step 7: 初始化电机结构...\n");
    motor_count = 0;
    for (int i = 1; i <= ctx.slavecount; i++) {
        if (init_motor(i) == 0) {
            printf("✓ 从站 %d 初始化为电机\n", i);
        }
    }
    printf("✓ 共初始化 %d 个电机\n\n", motor_count);
    
    for (int i = 0; i < EC_MAXSLAVE; i++) {
        last_positions[i] = 0;
    }
}

static void configure_motor_modes(void)
{
    printf("Step 8: 配置电机为力矩控制模式...\n");
    
    /* 先检查从站1是否存在 */
    int slave1_found = 0;
    for (int i = 0; i < motor_count; i++) {
        if (motors[i].slave_num == 1) {
            slave1_found = 1;
            update_motor_status(&motors[i]);
            /* 只有在故障状态时才跳过模式配置，其他状态都尝试配置 */
            if (motors[i].cia402_state == STATE_FAULT) {
                printf("  ⚠️  从站1处于故障状态（状态=%d），跳过模式配置\n", motors[i].cia402_state);
                safe_mode_only = 1;
                printf("✓ 跳过模式配置（将进入仅监控模式）\n\n");
                return;
            }
            break;
        }
    }
    
    if (!slave1_found) {
        printf("  ⚠️  未找到从站1，跳过模式配置\n");
        safe_mode_only = 1;
        printf("✓ 跳过模式配置（将进入仅监控模式）\n\n");
        return;
    }
    
    printf("  使用 Profile Torque Mode（模式4）- Profile Torque\n");
    printf("  目标力矩: %d\n", TARGET_TORQUE);
    
    /* 尝试在SAFE_OP状态下设置模式（某些驱动器允许在此状态下修改模式） */
    printf("  在SAFE_OP状态下尝试设置模式（SDO写入）...\n");
    
    for (int i = 0; i < motor_count; i++) {
        if (motors[i].slave_num == 1) {
            /* 使用 Profile Torque 模式（模式4） */
            int8_t mode_to_set = MODE_PROFILE_TORQUE;
            const char *mode_name = "Profile Torque";
            
            printf("  从站1: 设置为 %s Mode (模式 %d)\n", mode_name, mode_to_set);
            int ret = set_motor_mode(&motors[i], mode_to_set);
            if (ret != 0) {
                printf("  [警告] 从站1 模式设置失败，驱动器可能不支持Profile Torque模式\n");
                printf("  [提示] 电机将在当前模式（Profile Position模式1）下运行\n");
                printf("  [提示] 只能读取力矩反馈值，无法直接控制力矩\n");
                /* 模式设置失败时不进入安全模式，允许尝试使能（可能驱动器已有默认模式） */
            }
            
            printf("  从站1: 目标力矩 = %d\n", TARGET_TORQUE);
        } else {
            printf("  从站 %d: 保持原有模式（不修改）\n", motors[i].slave_num);
        }
    }
    printf("✓ 模式配置完成（仅从站1）\n\n");
}

static int switch_to_operational_state(void)
{
    printf("Step 9: 切换回 SAFE_OP 状态...\n");
    for (int i = 1; i <= ctx.slavecount; i++) {
        ctx.slavelist[i].state = EC_STATE_SAFE_OP;
        ecx_writestate(&ctx, i);
    }
    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
    ecx_readstate(&ctx);
    usleep(100000);
    printf("✓ 已进入 SAFE_OP 状态\n\n");
    
    printf("Step 10: 切换到 OP 状态...\n");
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
        printf("错误: 未能进入 OP 状态\n");
        ecx_readstate(&ctx);
        for (int i = 1; i <= ctx.slavecount; i++) {
            if (ctx.slavelist[i].state != EC_STATE_OPERATIONAL) {
                printf("  从站 %d 状态: 0x%02X 状态码: 0x%04X\n",
                       i, ctx.slavelist[i].state, ctx.slavelist[i].ALstatuscode);
            }
        }
        ecx_close(&ctx);
        return -1;
    }
    printf("✓ 已进入 OP 状态\n\n");
    return 0;
}

static void reset_runtime_arrays(void)
{
    for (int i = 0; i < EC_MAXSLAVE; i++) {
        last_cycle_positions[i] = 0;
        last_cycle_positions_valid[i] = 0;
        motor_enabled_safe[i] = 0;
    }
}

static void print_safety_banner(void)
{
    printf("========================================\n");
    if (safe_mode_only) {
        printf("⚠️  安全模式：仅监控模式\n");
        printf("  - 检测到电机未连接或状态不正常\n");
        printf("  - 程序将只读取和显示状态，不会发送任何控制命令\n");
        printf("  - 不会尝试使能电机或发送目标位置\n");
    } else {
        printf("安全提示：\n");
        printf("  - 从站1将以目标力矩 %d 运行\n", TARGET_TORQUE);
        printf("  - Profile Torque模式：电机将持续输出目标力矩\n");
        printf("  - 程序将实时显示目标力矩和实际力矩反馈值\n");
        printf("  - 电机将持续运行，直到按 Ctrl+C 停止\n");
    }
    printf("  - 按 Ctrl+C 可随时停止\n");
    printf("========================================\n\n");
}

static void wait_system_stabilize(void)
{
    printf("等待系统稳定（3秒）...\n");
    for (int wait = 0; wait < 1500; wait++) {
        ecx_send_processdata(&ctx);
        ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        usleep(2000);
    }
}

static void check_slave1_initial_state(void)
{
    printf("检查从站1状态...\n");
    int slave1_found = 0;
    for (int i = 0; i < motor_count; i++) {
        if (motors[i].slave_num == 1) {
            slave1_found = 1;
            update_motor_status(&motors[i]);
            
            /* 检查从站状态是否正常 */
            if (motors[i].cia402_state == STATE_FAULT) {
                printf("⚠️  从站1处于故障状态，将进入仅监控模式（不执行控制命令）\n");
                safe_mode_only = 1;
            } else if (motors[i].cia402_state == STATE_OPERATION_ENABLED) {
                motor_enabled_safe[1] = 1;
                printf("✓ 从站1已使能，可以开始力矩控制（目标力矩: %d）\n", TARGET_TORQUE);
            } else {
                /* 其他状态（如SWITCH_ON_DISABLED）也允许尝试使能 */
                printf("⚠️  从站1状态：%d，将尝试使能电机\n", motors[i].cia402_state);
                printf("  使能后将以目标力矩 %d 运行\n", TARGET_TORQUE);
                /* 不设置safe_mode_only，允许尝试使能 */
            }
            break;
        }
    }
    
    if (!slave1_found) {
        printf("⚠️  未找到从站1，将进入仅监控模式（不执行控制命令）\n");
        safe_mode_only = 1;
    }
    
    if (safe_mode_only) {
        printf("\n========================================\n");
        printf("⚠️  安全模式：仅监控，不执行任何控制命令\n");
        printf("  原因：电机未连接或状态不正常\n");
        printf("  程序将只读取和显示状态，不会发送控制命令\n");
        printf("========================================\n\n");
    } else {
        printf("  将尝试使能电机并进行力矩控制\n");
        printf("  目标力矩: %d\n", TARGET_TORQUE);
        printf("  注意：即使模式设置失败，也会尝试使能（使用驱动器默认模式）\n");
    }
    printf("\n");
}


static void run_control_loop(void)
{
    int cycle_count = 0;
    double time = 0.0;
    
    printf("========================================\n");
    printf("开始主循环（按 Ctrl+C 退出）\n");
    printf("电机将以目标力矩 %d 运行\n", TARGET_TORQUE);
    printf("程序将实时读取并显示目标力矩和实际力矩反馈值\n");
    printf("实际力矩值通过PDO（0x1A02 TxPdo）每个周期实时读取\n");
    printf("========================================\n\n");
    
    while (!stop_program) {
        ecx_send_processdata(&ctx);
        wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        cycle_count++;
        
        if (wkc >= expectedWKC) {
            for (int i = 0; i < motor_count; i++) {
                if (motors[i].slave_num != 1) {
                    continue;
                }
                
                update_motor_status(&motors[i]);
                
                /* 仅在非安全模式下才尝试使能电机 */
                if (!safe_mode_only) {
                    enable_motor(&motors[i]);
                    
                    if (motors[i].cia402_state == STATE_OPERATION_ENABLED && !motor_enabled_safe[1]) {
                        motor_enabled_safe[1] = 1;
                        printf("✓ 从站1已自动使能（状态机转换完成）\n");
                        
                        /* 在OPERATION_ENABLED状态下再次尝试设置Profile Torque模式 */
                        if (motors[i].mode_display != MODE_PROFILE_TORQUE) {
                            printf("  [提示] 当前模式显示值=%d，尝试在运行时切换到Profile Torque模式...\n", motors[i].mode_display);
                            int ret = set_motor_mode(&motors[i], MODE_PROFILE_TORQUE);
                            if (ret == 0 && motors[i].mode_display == MODE_PROFILE_TORQUE) {
                                printf("  ✓ 成功切换到Profile Torque模式，开始力矩控制（目标力矩: %d）\n", TARGET_TORQUE);
                            } else {
                                printf("  ⚠️  模式切换失败，当前模式=%d（Profile Position），只能读取力矩反馈，无法控制力矩\n", motors[i].mode_display);
                            }
                        } else {
                            printf("  ✓ 已在Profile Torque模式，开始力矩控制（目标力矩: %d）\n", TARGET_TORQUE);
                        }
                    }
                } else {
                    /* 安全模式：不执行任何控制命令，只监控状态 */
                    /* 确保控制字为禁用状态 */
                    if (motors[i].outputs) {
                        write_u16(motors[i].outputs, motors[i].offset_control_word, CW_DISABLE_VOLTAGE);
                    }
                }
                
                /* 实际力矩值现在通过PDO直接读取（在update_motor_status中），无需SDO */
                
                if (motors[i].cia402_state == STATE_FAULT) {
                    continue;
                }
                
                /* 仅在安全状态下（OPERATION_ENABLED）且已在Profile Torque模式时才允许发送目标力矩 */
                if (!safe_mode_only && motors[i].outputs && 
                    motors[i].cia402_state == STATE_OPERATION_ENABLED && 
                    motor_enabled_safe[1] &&
                    motors[i].mode_display == MODE_PROFILE_TORQUE) {
                    
                    /* 设置目标力矩（Profile Torque模式：通过SDO发送） */
                    /* 每5个周期设置一次（提高控制频率），但SDO访问不能太频繁 */
                    if (cycle_count % 5 == 0) {
                        set_target_torque(&motors[i], TARGET_TORQUE);
                    }
                } else if (!safe_mode_only && motors[i].outputs) {
                    /* 非安全状态时，设置目标力矩为0（停止电机） */
                    if (cycle_count % 100 == 0) {
                        set_target_torque(&motors[i], 0);
                    }
                }
            }
            
            /* 每100个周期（0.05秒）输出一次状态，显示实际力矩反馈值 */
            if (cycle_count % 100 == 0) {
                printf("\n--- 周期 %d (时间 %.3f s) ---\n", cycle_count, time);
                fflush(stdout);  // 确保状态信息及时输出
                for (int i = 0; i < motor_count; i++) {
                    if (motors[i].slave_num == 4 && motors[i].cia402_state == STATE_FAULT) {
                        continue;
                    }
                    if (motors[i].slave_num == 1) {
                        /* 从站1：显示目标力矩和实际力矩反馈值 */
                        printf("  [从站1] 力矩控制状态\n");
                        printf("  ════════════════════════════════════\n");
                        printf("  目标力矩: %d\n", motors[i].target_torque);
                        printf("  >>> 实际力矩: %d <<<\n", motors[i].actual_torque);
                        printf("  力矩差值: %d\n", motors[i].target_torque - motors[i].actual_torque);
                        printf("  实际位置: %d\n", motors[i].actual_position);
                        printf("  状态字: 0x%04X\n", motors[i].status_word);
                        printf("  模式显示值: %d (期望=4 Profile Torque)", motors[i].mode_display);
                        if (motors[i].mode_display == MODE_PROFILE_TORQUE) {
                            printf(" ✓\n");
                        } else {
                            printf(" ✗ 模式可能未正确设置！\n");
                        }
                        printf("  CiA-402状态: %d", motors[i].cia402_state);
                        if (motors[i].cia402_state == STATE_OPERATION_ENABLED) {
                            printf(" (已使能)");
                        } else if (motors[i].cia402_state == STATE_FAULT) {
                            printf(" (故障)");
                        } else {
                            printf(" (未完全使能)");
                        }
                        printf("\n");
                        printf("  ════════════════════════════════════\n");
                    } else {
                        print_motor_status_detailed(&motors[i], last_positions);
                    }
                }
            }
            
            time += CYCLE_TIME_US / 1000000.0;
        } else {
            if (cycle_count % 500 == 0) {
                printf("警告: WKC=%d (期望 %d) - 可能有 %d 个从站未响应\n", 
                       wkc, expectedWKC, expectedWKC - wkc);
                if (wkc == 10 && expectedWKC == 12) {
                    printf("  提示: 从站4可能未进入OPERATION_ENABLED状态，这是正常的\n");
                }
            }
            for (int i = 0; i < motor_count; i++) {
                if (motors[i].slave_num <= ctx.slavecount) {
                    update_motor_status(&motors[i]);
                }
            }
        }
        
        usleep(CYCLE_TIME_US);
    }
}

static void shutdown_system(void)
{
    printf("\n\n========================================\n");
    printf("正在关闭...\n");
    printf("========================================\n");
    
    for (int i = 0; i < motor_count; i++) {
        write_u16(motors[i].outputs, motors[i].offset_control_word, CW_DISABLE_VOLTAGE);
    }
    ecx_send_processdata(&ctx);
    usleep(100000);
    
    ctx.slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(&ctx, 0);
    ecx_statecheck(&ctx, 0, EC_STATE_INIT, EC_TIMEOUTSTATE);
    
    ecx_close(&ctx);
    
    printf("✓ 程序结束\n");
}

/* ========================= 主程序 ========================= */

int main(int argc, char *argv[])
{
    signal(SIGINT, sigint_handler);                           // 注册 Ctrl+C 信号处理，用于安全退出
    
    if (argc < 2) {                                           // 检查命令行参数是否包含网卡名称
        printf("Usage: %s <ifname>\n", argv[0]);             // 打印使用方法（英文）
        printf("Example: %s enp2s0\n", argv[0]);             // 给出示例
        return 1;                                             // 参数不足直接退出
    }
    
    printf("========================================\n");        // 打印分隔线
    printf("SOEM CiA-402 电机控制示例\n");                    // 打印示例标题
    printf("========================================\n\n");    // 打印分隔线并换行
    
    if (setup_ethercat_interface(argv[1]) != 0) {              // 初始化 EtherCAT 接口（失败则退出）
        return -1;
    }
    
    configure_mailbox_handlers();                              // 配置邮箱处理器（循环处理 CoE 通信）
    wait_for_slaves_safe_op();                                 // 等待所有从站进入 SAFE_OP
    initialize_motor_structures();                             // 初始化自定义电机结构体
    configure_motor_modes();                                   // 配置从站1的工作模式
    
    if (switch_to_operational_state() != 0) {                  // 切换系统到 OPERATIONAL 状态
        return -1;                                             // 切换失败则退出
    }
    
    reset_runtime_arrays();                                    // 重置运行时数组（速度检查等）
    print_safety_banner();                                     // 打印安全提示
    wait_system_stabilize();                                   // 等待系统稳定 3 秒
    check_slave1_initial_state();                              // 检查从站1是否已在 OPERATION_ENABLED
    run_control_loop();                                        // 进入周期控制循环
    shutdown_system();                                         // 退出时执行安全关闭
    
    return 0;                                                  // 正常结束程序
}


