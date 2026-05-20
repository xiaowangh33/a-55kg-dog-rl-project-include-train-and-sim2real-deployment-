/*
 * ec_sample_sea_three.c
 * 
 * 基于 SOEM 的 SEA 驱动器十电机同步位置控制示例
 * 
 * 功能：
 * 1. 同时控制十个电机（从站1-10）
 * 2. 使用 Profile Position Mode (模式1)
 * 3. 通过终端输入控制目标位置
 * 4. 实时显示十个电机的实际位置和状态
 * 
 * PDO 映射配置（与 ec_sample_sea_true.c 相同）：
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
 *     Mode of operation (0x6060:0) @ offset 14 (1 byte)
 *     Padding @ offset 15 (1 byte)
 * 
 * 编译：
 * gcc -o ec_sample_sea_three ec_sample_sea_three.c -I../../include -L../../build -lsoem -lm -lpthread
 * 
 * 使用：
 * sudo ./ec_sample_sea_three enp2s0
 * 
 * 终端命令：
 *  set <motor_id> <position>  - 设置指定电机的目标位置（1-10）
 *  setall <position>           - 同时设置所有十个电机的目标位置
 *  home                         - 所有电机回到零位（位置0）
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
#define CYCLE_TIME_US 500  // 500us 周期 (2000Hz)

/* CiA-402 对象索引 */
#define OBJ_CONTROL_WORD     0x6040
#define OBJ_STATUS_WORD      0x6041
#define OBJ_MODE_OF_OP       0x6060
#define OBJ_MODE_OF_OP_DISP  0x6061
#define OBJ_ACTUAL_POS       0x6064
#define OBJ_TARGET_POS       0x607A
#define OBJ_TARGET_VEL       0x60FF
#define OBJ_TARGET_TORQUE    0x6071
#define OBJ_TORQUE_ACTUAL    0x6077
#define OBJ_MAX_TORQUE       0x6072
#define OBJ_POSITION_OFFSET  0x60B0  // 位置偏移量（用于重置位置）
#define OBJ_PROFILE_VELOCITY 0x6081  // Profile Velocity (通过SDO设置)
#define OBJ_PROFILE_ACCEL    0x6083  // Profile Acceleration
#define OBJ_PROFILE_DECEL    0x6084  // Profile Deceleration

/* CiA-402 模式 */
#define MODE_PROFILE_POSITION  1
#define MODE_PROFILE_VELOCITY  3
#define MODE_PROFILE_TORQUE    4
#define MODE_CSP               8

/* CiA-402 控制字 */
#define CW_SHUTDOWN           0x0006
#define CW_SWITCH_ON          0x0007
#define CW_DISABLE_VOLTAGE    0x0000
#define CW_QUICK_STOP         0x0002
#define CW_ENABLE_OPERATION   0x000F
#define CW_NEW_SETPOINT       0x001F
#define CW_FAULT_RESET        0x0080
#define CW_RESET_POSITION     0x004F  // 使能操作 + Reset position (bit 6=1)
#define CW_RESET_POS_BIT6     0x0040  // Reset position bit (bit 6)

/* CiA-402 状态字位掩码 */
#define STATUS_READY_TO_SWITCH_ON  0x0040
#define STATUS_SWITCHED_ON         0x0021
#define STATUS_OPERATION_ENABLED   0x0237
#define STATUS_FAULT               0x0008

/* 位置控制参数 */
#define DEFAULT_PROFILE_VELOCITY   10000   // 默认速度（降低速度，更安全）
#define DEFAULT_PROFILE_ACCEL      50000   // 默认加速度 (counts/s²)
#define DEFAULT_PROFILE_DECEL      50000   // 默认减速度 (counts/s²)
#define DEFAULT_MAX_TORQUE         1000    // 默认最大力矩
#define POSITION_TOLERANCE         10      // 位置容差（认为到达目标）
#define MAX_POSITION_ERROR         1000000 // 最大允许位置误差（安全保护）

/* 轨迹规划参数 */
#define TRAJ_MAX_VELOCITY_COUNTS_PER_SEC  5000   // 轨迹规划最大速度 (counts/s)
// 每个周期最大位置增量计算：速度(counts/s) * 周期时间(s)
// = 5000 * (500/1000000) = 2.5 counts/cycle，取整为2
#define TRAJ_MAX_INCREMENT_PER_CYCLE      2      // 每个周期最大位置增量 (counts/cycle)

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
    int offset_actual_pos;
    int offset_actual_torque;
    int offset_status_word;
    int offset_mode_disp;
    
    /* RxPdo 0x1605 (16 bytes): */
    int offset_target_pos;
    int offset_target_vel;
    int offset_target_torque;
    int offset_max_torque;
    int offset_control_word;
    int offset_mode_of_op;
    
    /* 状态 */
    uint16_t status_word;
    int32_t actual_position;
    int32_t target_position;
    int16_t actual_torque;
    int8_t mode_display;
    uint16_t control_word;
    int8_t mode_of_operation;
    uint32_t profile_velocity;
    int16_t max_torque;
    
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
    int position_reached;  // 是否到达目标位置
} motor_t;

/* 轨迹规划器结构 */
typedef struct {
    int32_t target_position;      // 目标位置（命令的目标）
    int32_t current_position;     // 当前规划位置（逐步接近目标）
    int active;                    // 轨迹规划是否激活
} trajectory_planner_t;

static motor_t motors[EC_MAXSLAVE];
static int motor_count = 0;
static int motor_enabled_safe[EC_MAXSLAVE] = {0};
static int motor_enabled_printed[EC_MAXSLAVE] = {0};  // 是否已打印使能消息（避免重复打印）
static int32_t last_target_positions[EC_MAXSLAVE] = {0};  // 上次目标位置
static int setpoint_state[EC_MAXSLAVE] = {0};  // 新设定点状态：0=未设置, 1=清除bit4, 2=设置bit4
static int reset_position_state[EC_MAXSLAVE] = {0};  // 重置位置状态：0=空闲, 1=已清除bit6, 2=已设置bit6

/* 轨迹规划器 */
static trajectory_planner_t trajectory[EC_MAXSLAVE] = {0};

/* 命令处理相关 */
static pthread_mutex_t cmd_mutex = PTHREAD_MUTEX_INITIALIZER;

/* ========================= 辅助函数 ========================= */

static inline int32_t read_s32(uint8_t *data, int offset)
{
    if (offset < 0 || data == NULL) return 0;
    /* 直接使用memcpy，避免对齐问题 */
    int32_t value;
    memcpy(&value, data + offset, sizeof(int32_t));
    return value;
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

static inline void write_u32(uint8_t *data, int offset, uint32_t value)
{
    if (offset < 0 || data == NULL) return;
    uint32_t *ptr = (uint32_t *)(data + offset);
    *ptr = value;
}

/* 初始化PDO偏移 */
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
    motor->offset_mode_of_op = 14;
    
    // 暂时禁用警告信息
    // if (motor->input_size != 10) {
    //     printf("⚠️  警告: 从站 %d 输入 PDO 大小 (%d 字节) 与预期 (10 字节) 不匹配\n",
    //            motor->slave_num, motor->input_size);
    // }
    // if (motor->output_size != 16) {
    //     printf("⚠️  警告: 从站 %d 输出 PDO 大小 (%d 字节) 与预期 (16 字节) 不匹配\n",
    //            motor->slave_num, motor->output_size);
    // }
}

/* 更新电机状态（从PDO读取） */
static void update_motor_status(motor_t *motor)
{
    if (!motor || !motor->inputs) return;
    
    motor->status_word = read_u16(motor->inputs, motor->offset_status_word);
    motor->actual_position = read_s32(motor->inputs, motor->offset_actual_pos);
    motor->actual_torque = read_s16(motor->inputs, motor->offset_actual_torque);
    motor->mode_display = read_u8(motor->inputs, motor->offset_mode_disp);
    
    /* 检查是否到达目标位置 */
    int32_t error = abs(motor->actual_position - motor->target_position);
    motor->position_reached = (error <= POSITION_TOLERANCE);
    
    /* 更新CiA-402状态机状态
     * 状态字位定义（bit 0-10）：
     * bit 0: Ready to switch on
     * bit 1: Switched on
     * bit 2: Operation enabled
     * bit 3: Fault
     * bit 4: Voltage enabled
     * bit 5: Quick stop
     * bit 6: Switch on disabled
     * bit 10: Target reached
     */
    if (motor->status_word & 0x0008) {
        /* bit 3 = 1: Fault */
        motor->cia402_state = STATE_FAULT;
        motor->fault = 1;
    } else if ((motor->status_word & 0x004F) == 0x0000) {
        /* bit[0:6] = 000 0000: Not ready to switch on */
        motor->cia402_state = STATE_NOT_READY;
        motor->fault = 0;
    } else if ((motor->status_word & 0x004F) == 0x0040) {
        /* bit[0:6] = 100 0000: Switch on disabled */
        motor->cia402_state = STATE_SWITCH_ON_DISABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x0021) {
        /* bit[0:6] = 001 0001: Ready to switch on */
        motor->cia402_state = STATE_READY_TO_SWITCH_ON;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x0023) {
        /* bit[0:6] = 001 0011: Switched on */
        motor->cia402_state = STATE_SWITCHED_ON;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x0027) {
        /* bit[0:6] = 001 0111: Operation enabled */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x0037) {
        /* bit[0:6] = 011 0111: Operation enabled (完全使能) */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x027F) == 0x0237) {
        /* bit[0:6] = 010 0111: Operation enabled (另一种状态，含bit 10) */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x006B || (motor->status_word & 0x006F) == 0x026B) {
        /* bit[0:6] = 110 1011: Operation enabled (状态字0x06B7的情况，bit 2=1表示已使能) */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) >= 0x0027) {
        /* bit[0:6] >= 001 0111，且bit 2=1，可能是 OPERATION_ENABLED 的变体 */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else {
        /* 其他情况，尝试判断 */
        /* 首先检查bit 2 (Operation enabled) - 这是最关键的判断 */
        if ((motor->status_word & 0x0004)) {
            /* bit 2 = 1: Operation enabled */
            motor->cia402_state = STATE_OPERATION_ENABLED;
            motor->fault = 0;
        } else if ((motor->status_word & 0x0040)) {
            /* bit 6 = 1: Switch on disabled */
            motor->cia402_state = STATE_SWITCH_ON_DISABLED;
            motor->fault = 0;
        } else if ((motor->status_word & 0x006F) == 0x0021) {
            /* bit[0:6] = 001 0001: Ready to switch on */
            motor->cia402_state = STATE_READY_TO_SWITCH_ON;
            motor->fault = 0;
        } else if ((motor->status_word & 0x006F) == 0x0023) {
            /* bit[0:6] = 001 0011: Switched on */
            motor->cia402_state = STATE_SWITCHED_ON;
            motor->fault = 0;
        } else {
            /* 默认认为是 SWITCHED_ON */
            motor->cia402_state = STATE_SWITCHED_ON;
            motor->fault = 0;
        }
    }
}

/* 通过PDO设置电机模式 */
static void set_motor_mode_pdo(motor_t *motor, int8_t mode)
{
    if (!motor || !motor->outputs) return;
    write_u8(motor->outputs, motor->offset_mode_of_op, (uint8_t)mode);
    motor->mode_of_operation = mode;
}

/* 通过PDO设置目标位置（直接设置，用于轨迹规划后的实际发送） */
static int set_target_position_pdo(motor_t *motor, int32_t position)
{
    if (!motor || !motor->outputs) return -1;
    
    write_s32(motor->outputs, motor->offset_target_pos, position);
    motor->target_position = position;
    return 0;
}

/* 更新轨迹规划器（每个周期调用，逐步接近目标位置） */
static void update_trajectory_planner(motor_t *motor)
{
    if (!motor) return;
    
    int slave_idx = motor->slave_num;
    trajectory_planner_t *traj = &trajectory[slave_idx];
    
    if (!traj->active) {
        /* 轨迹规划未激活，保持current_position不变（不更新为actual_position） */
        /* 这样可以避免因为编码器噪声导致的位置抖动 */
        return;
    }
    
    /* 计算到目标位置的距离 */
    int32_t remaining = traj->target_position - traj->current_position;
    int32_t abs_remaining = (remaining > 0) ? remaining : -remaining;
    
    if (abs_remaining <= POSITION_TOLERANCE) {
        /* 已到达目标位置（在容差范围内） */
        traj->current_position = traj->target_position;
        traj->active = 0;  // 停止轨迹规划
        return;
    }
    
    /* 计算本次周期的位置增量（限制最大增量） */
    int32_t increment = 0;
    if (abs_remaining > TRAJ_MAX_INCREMENT_PER_CYCLE) {
        /* 距离还很大，使用最大增量 */
        increment = (remaining > 0) ? TRAJ_MAX_INCREMENT_PER_CYCLE : -TRAJ_MAX_INCREMENT_PER_CYCLE;
    } else {
        /* 距离很小，直接使用剩余距离 */
        increment = remaining;
    }
    
    /* 更新规划位置 */
    traj->current_position += increment;
}

/* 设置轨迹规划目标位置（用户命令接口） */
static void set_trajectory_target(int motor_id, int32_t target_position)
{
    if (motor_id < 1 || motor_id >= EC_MAXSLAVE) return;
    
    trajectory_planner_t *traj = &trajectory[motor_id];
    
    /* 设置新的目标位置 */
    traj->target_position = target_position;
    
    /* 如果轨迹规划未激活，从当前位置开始 */
    if (!traj->active) {
        /* 查找对应的电机结构 */
        for (int i = 0; i < motor_count; i++) {
            if (motors[i].slave_num == motor_id) {
                traj->current_position = motors[i].actual_position;
                break;
            }
        }
        traj->active = 1;  // 激活轨迹规划
    }
}

/* 通过PDO设置速度 */
static void set_profile_velocity_pdo(motor_t *motor, uint32_t velocity)
{
    if (!motor || !motor->outputs) return;
    write_u32(motor->outputs, motor->offset_target_vel, velocity);
    motor->profile_velocity = velocity;
}

/* 通过PDO设置最大力矩 */
static void set_max_torque_pdo(motor_t *motor, uint16_t max_torque)
{
    if (!motor || !motor->outputs) return;
    write_u16(motor->outputs, motor->offset_max_torque, max_torque);
    motor->max_torque = max_torque;
}

/* 通过SDO设置Profile Velocity（用于Profile Position模式） */
static int set_profile_velocity_sdo(motor_t *motor, uint32_t velocity)
{
    if (!motor || motor->slave_num < 1 || motor->slave_num > ctx.slavecount) {
        return -1;
    }
    
    uint32_t velocity_u32 = velocity;
    int wkc = ecx_SDOwrite(&ctx, motor->slave_num, OBJ_PROFILE_VELOCITY, 0x00, FALSE,
                           sizeof(uint32_t), &velocity_u32, EC_TIMEOUTRXM);
    if (wkc > 0) {
        return 0;
    }
    return -1;
}

/* 通过SDO设置Profile Acceleration */
static int set_profile_acceleration_sdo(motor_t *motor, uint32_t acceleration)
{
    if (!motor || motor->slave_num < 1 || motor->slave_num > ctx.slavecount) {
        return -1;
    }
    
    uint32_t accel_u32 = acceleration;
    int wkc = ecx_SDOwrite(&ctx, motor->slave_num, OBJ_PROFILE_ACCEL, 0x00, FALSE,
                           sizeof(uint32_t), &accel_u32, EC_TIMEOUTRXM);
    if (wkc > 0) {
        return 0;
    }
    return -1;
}

/* 通过SDO设置Profile Deceleration */
static int set_profile_deceleration_sdo(motor_t *motor, uint32_t deceleration)
{
    if (!motor || motor->slave_num < 1 || motor->slave_num > ctx.slavecount) {
        return -1;
    }
    
    uint32_t decel_u32 = deceleration;
    int wkc = ecx_SDOwrite(&ctx, motor->slave_num, OBJ_PROFILE_DECEL, 0x00, FALSE,
                           sizeof(uint32_t), &decel_u32, EC_TIMEOUTRXM);
    if (wkc > 0) {
        return 0;
    }
    return -1;
}

/* 通过SDO设置电机模式（在PRE_OP状态下调用） */
static int set_motor_mode_sdo(int slave_num, int8_t mode)
{
    if (slave_num < 1 || slave_num > ctx.slavecount) {
        return -1;
    }
    
    int8_t mode_s8 = (int8_t)mode;
    int wkc = ecx_SDOwrite(&ctx, slave_num, OBJ_MODE_OF_OP, 0x00, FALSE,
                           sizeof(int8_t), &mode_s8, EC_TIMEOUTRXM);
    if (wkc > 0) {
        return 0;
    }
    return -1;
}

/* 重置编码器位置为0（通过Controlword bit 6上升沿触发）*/
static int reset_motor_position(motor_t *motor)
{
    if (!motor || !motor->outputs) return -1;
    
    /* 方法1: 通过Controlword bit 6 (Reset position) 触发 */
    /* 需要产生上升沿：先清除bit6，再设置bit6 */
    int slave_idx = motor->slave_num;
    static int32_t saved_positions[EC_MAXSLAVE] = {0};  // 保存重置前的位置
    
    if (reset_position_state[slave_idx] == 0) {
        /* 第一步：保存当前位置，清除bit 6，保持其他使能位 */
        saved_positions[slave_idx] = motor->actual_position;
        uint16_t cw = CW_ENABLE_OPERATION;  // 0x000F (bit 6=0)
        write_u16(motor->outputs, motor->offset_control_word, cw);
        reset_position_state[slave_idx] = 1;
        return 0;  // 需要等待下一个周期
    } else if (reset_position_state[slave_idx] == 1) {
        /* 第二步：设置bit 6 (产生上升沿，触发位置重置) */
        uint16_t cw = CW_ENABLE_OPERATION | CW_RESET_POS_BIT6;  // 0x004F
        write_u16(motor->outputs, motor->offset_control_word, cw);
        reset_position_state[slave_idx] = 2;
        return 0;  // 需要等待下一个周期确认
    } else {
        /* 第三步：清除bit 6，完成重置序列 */
        uint16_t cw = CW_ENABLE_OPERATION;  // 0x000F
        write_u16(motor->outputs, motor->offset_control_word, cw);
        
        /* 检查位置是否真的被重置了 */
        int32_t current_pos = motor->actual_position;
        
        /* 如果Controlword方法没有生效，尝试使用Position Offset */
        if (current_pos != 0 && abs(current_pos - saved_positions[slave_idx]) < 100) {
            /* 位置没有改变（变化小于100），Controlword方法可能不支持，尝试Position Offset方法 */
            int32_t offset = -current_pos;
            int wkc = ecx_SDOwrite(&ctx, motor->slave_num, OBJ_POSITION_OFFSET, 0x00, FALSE,
                                  sizeof(int32_t), &offset, EC_TIMEOUTRXM);
            if (wkc > 0) {
                /* 等待一下让offset生效 */
                ecx_send_processdata(&ctx);
                ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
                update_motor_status(motor);
                printf("  [备选方法] 电机%d: 通过Position Offset (0x60B0) 重置位置: %d -> %d\n", 
                       motor->slave_num, current_pos, motor->actual_position);
            } else {
                // 暂时禁用警告信息
                // printf("  ⚠️  电机%d: Position Offset方法也失败，可能需要手动检查\n", 
                //        motor->slave_num);
            }
        }
        
        reset_position_state[slave_idx] = 0;
        return 1;  // 重置序列完成
    }
}

/* 请求重置电机位置 */
static void request_reset_position(int motor_id)
{
    for (int i = 0; i < motor_count; i++) {
        if (motors[i].slave_num == motor_id) {
            reset_position_state[motor_id] = 0;  // 启动重置序列
            break;
        }
    }
}

/* 使能电机（CiA-402状态机） */
static void enable_motor(motor_t *motor)
{
    if (!motor || !motor->outputs) return;
    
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
            /* 从SWITCHED_ON到OPERATION_ENABLED：发送CW_ENABLE_OPERATION (0x000F) */
            write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
            break;
        case STATE_OPERATION_ENABLED:
            /* CSP模式（模式8）：不需要New Setpoint命令，目标位置变化会自动触发运动 */
            if (motor->mode_of_operation == MODE_CSP) {
                /* CSP模式只需要保持ENABLE_OPERATION控制字，位置命令周期性发送即可 */
                write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
                last_target_positions[motor->slave_num] = motor->target_position;
            } else if (motor->mode_of_operation == MODE_PROFILE_POSITION) {
                /* Profile Position模式需要正确的新设定点触发 */
                int32_t target_diff = motor->target_position - last_target_positions[motor->slave_num];
                int32_t abs_diff = (target_diff > 0) ? target_diff : -target_diff;
                
                if (abs_diff >= 1) {
                    /* 目标位置有变化，需要触发新设定点（bit 4上升沿） */
                    if (setpoint_state[motor->slave_num] == 0 || setpoint_state[motor->slave_num] == 2) {
                        /* 先清除 bit 4 */
                        write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
                        setpoint_state[motor->slave_num] = 1;
                    } else if (setpoint_state[motor->slave_num] == 1) {
                        /* 设置 bit 4（产生上升沿，触发新设定点） */
                        write_u16(motor->outputs, motor->offset_control_word, CW_NEW_SETPOINT);
                        setpoint_state[motor->slave_num] = 2;
                        last_target_positions[motor->slave_num] = motor->target_position;
                    }
                } else {
                    /* 目标位置没有变化，保持当前控制字状态 */
                    if (setpoint_state[motor->slave_num] == 2) {
                        write_u16(motor->outputs, motor->offset_control_word, CW_NEW_SETPOINT);
                    } else {
                        write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
                    }
                }
            } else {
                /* 其他模式：保持基本使能状态 */
                write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
            }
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
    printf("✓ 找到 %d 个从站\n\n", ctx.slavecount);
    
    // 暂时禁用警告信息
    // if (ctx.slavecount < 10) {
    //     printf("⚠️  警告: 只找到 %d 个从站，期望至少10个\n", ctx.slavecount);
    // }
    
    printf("Step 3: 配置PDO（使用0x1605 RxPdo和0x1A02 TxPdo）...\n");
    
    for (int i = 1; i <= ctx.slavecount && i <= 10; i++) {
        ec_slavet *slave = &ctx.slavelist[i];
        printf("  配置从站 %d 的PDO...\n", i);
        
        slave->state = EC_STATE_PRE_OP;
        ecx_writestate(&ctx, i);
        ecx_statecheck(&ctx, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE * 2);
        ecx_readstate(&ctx);
        usleep(200000);
        
        clear_pdo_assignments(&ctx, i, ECT_SDO_TXPDOASSIGN);
        clear_pdo_assignments(&ctx, i, ECT_SDO_RXPDOASSIGN);
        
        uint32_t rxpdo_list[] = { 0x1605 };
        uint32_t txpdo_list[] = { 0x1A02 };
        write_pdo_assignments(&ctx, i, ECT_SDO_RXPDOASSIGN, rxpdo_list, 1);
        write_pdo_assignments(&ctx, i, ECT_SDO_TXPDOASSIGN, txpdo_list, 1);
        
        /* 在PRE_OP状态下通过SDO设置模式为CSP */
        int ret_mode = set_motor_mode_sdo(i, MODE_CSP);
        if (ret_mode == 0) {
            printf("  ✓ 从站 %d 模式已设置为 CSP (Cyclic Synchronous Position, 模式8)\n", i);
        } else {
            printf("  ⚠️  从站 %d 模式设置失败，将在运行时通过PDO设置\n", i);
        }
        
        printf("  ✓ 从站 %d PDO配置完成\n", i);
        
        slave->state = EC_STATE_SAFE_OP;
        ecx_writestate(&ctx, i);
        ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
        ecx_readstate(&ctx);
        usleep(200000);
    }
    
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
    
    int max_slaves = (ctx.slavecount < 10) ? ctx.slavecount : 10;
    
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
        motors[motor_count].target_position = 0;
        motors[motor_count].mode_of_operation = MODE_CSP;  // 使用CSP模式（周期同步位置）
        motors[motor_count].profile_velocity = DEFAULT_PROFILE_VELOCITY;
        motors[motor_count].max_torque = DEFAULT_MAX_TORQUE;
        motors[motor_count].position_reached = 0;
        
                    /* 初始化状态变量 */
                    last_target_positions[i] = 0;
                    setpoint_state[i] = 0;
                    /* 初始化轨迹规划器 */
                    trajectory[i].target_position = 0;
                    trajectory[i].current_position = 0;
                    trajectory[i].active = 0;
        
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
    
    for (int i = 1; i <= ctx.slavecount && i <= 10; i++) {
        ctx.slavelist[i].state = EC_STATE_SAFE_OP;
        ecx_writestate(&ctx, i);
    }
    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
    ecx_readstate(&ctx);
    usleep(100000);
    printf("✓ 已进入 SAFE_OP 状态\n\n");
    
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
    /* 直接输出到stderr，避免被缓冲 */
    fprintf(stderr, "\n收到中断信号，正在关闭...\n");
    fflush(stderr);
}

/* ========================= 命令处理线程 ========================= */

static void print_help(void)
{
    printf("\n");
    printf("═══════════════════════════════════════════════════════\n");
    printf("                   命令帮助\n");
    printf("═══════════════════════════════════════════════════════\n");
    printf("  set <motor_id> <position>  - 设置电机目标位置\n");
    printf("                               例: set 1 1000  (电机1移动到1000)\n");
    printf("  setall <position>          - 所有电机同时移动到相同位置\n");
    printf("                               例: setall 500  (所有电机移动到500)\n");
    printf("  home                       - 所有电机回到零位（位置0）\n");
    printf("  reset <motor_id>           - 重置指定电机的编码器位置为0\n");
    printf("                               例: reset 1  (重置电机1的编码器位置)\n");
    printf("  resetall                   - 重置所有电机的编码器位置为0\n");
    printf("  status                     - 显示当前所有电机状态\n");
    printf("  help                       - 显示此帮助信息\n");
    printf("  quit                       - 退出程序\n");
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
        int slave_idx = motors[i].slave_num;
        int32_t target = trajectory[slave_idx].active ? 
            trajectory[slave_idx].target_position : motors[i].target_position;
        int32_t current_planned = trajectory[slave_idx].active ? 
            trajectory[slave_idx].current_position : motors[i].target_position;
        printf("电机 %d:\n", motors[i].slave_num);
        printf("  实际位置: %d\n", motors[i].actual_position);
        printf("  规划位置: %d\n", current_planned);
        printf("  目标位置: %d\n", target);
        printf("  位置误差: %d %s\n", 
               abs(motors[i].actual_position - target),
               motors[i].position_reached ? "✓已到达" : "");
        if (trajectory[slave_idx].active) {
            printf("  轨迹规划: 激活中\n");
        }
        printf("  状态字: 0x%04X\n", motors[i].status_word);
        printf("  模式: %d", motors[i].mode_display);
        if (motors[i].mode_display == MODE_CSP) {
            printf(" (CSP) ✓\n");
        } else if (motors[i].mode_display == MODE_PROFILE_POSITION) {
            printf(" (Profile Position) ✓\n");
        } else {
            printf(" (期望=8 CSP)\n");
        }
        printf("  状态: %s\n", 
               motors[i].cia402_state == STATE_OPERATION_ENABLED ? "已使能" : "未使能");
        if (i < motor_count - 1) printf("\n");
    }
    printf("═══════════════════════════════════════════════════════\n");
    printf("\n");
    printf("> ");  // 重新显示提示符
    fflush(stdout);
}

static void* command_thread(void *arg)
{
    char line[256];
    char cmd[64];
    int motor_id;
    int32_t position;
    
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
        
        if (strcmp(cmd, "set") == 0) {
            if (sscanf(line, "%s %d %" SCNd32, cmd, &motor_id, &position) == 3) {
                if (motor_id >= 1 && motor_id <= motor_count) {
                    int idx = motor_id - 1;
                    int32_t current_pos = motors[idx].actual_position;
                    /* 使用轨迹规划器设置目标位置（会自动进行匀速规划） */
                    set_trajectory_target(motor_id, position);
                    printf("✓ 设置电机 %d 目标位置: %d (当前位置: %d，将通过轨迹规划匀速到达)\n", 
                           motor_id, position, current_pos);
                } else {
                    printf("错误: 电机ID必须在1-%d之间\n", motor_count);
                }
            } else {
                printf("错误: 用法 - set <motor_id> <position>\n");
            }
        }
        else if (strcmp(cmd, "setall") == 0) {
            if (sscanf(line, "%s %" SCNd32, cmd, &position) == 2) {
                for (int i = 0; i < motor_count; i++) {
                    set_trajectory_target(motors[i].slave_num, position);
                }
                printf("✓ 设置所有电机目标位置: %d（将通过轨迹规划匀速到达）\n", position);
            } else {
                printf("错误: 用法 - setall <position>\n");
            }
        }
        else if (strcmp(cmd, "home") == 0) {
            for (int i = 0; i < motor_count; i++) {
                set_trajectory_target(motors[i].slave_num, 0);
            }
            printf("✓ 所有电机回到零位（将通过轨迹规划匀速到达）\n");
        }
        else if (strcmp(cmd, "reset") == 0) {
            if (sscanf(line, "%s %d", cmd, &motor_id) == 2) {
                if (motor_id >= 1 && motor_id <= motor_count) {
                    request_reset_position(motor_id);
                    printf("✓ 请求重置电机 %d 的编码器位置为0（需要2-3个周期完成）\n", motor_id);
                } else {
                    printf("错误: 电机ID必须在1-%d之间\n", motor_count);
                }
            } else {
                printf("错误: 用法 - reset <motor_id>\n");
            }
        }
        else if (strcmp(cmd, "resetall") == 0) {
            for (int i = 0; i < motor_count; i++) {
                request_reset_position(motors[i].slave_num);
            }
            printf("✓ 请求重置所有电机的编码器位置为0（需要2-3个周期完成）\n");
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
            break;  // 立即退出命令线程
        }
        else {
            printf("未知命令: %s (输入 'help' 查看帮助)\n", cmd);
        }
        
        pthread_mutex_unlock(&cmd_mutex);
        
        if (!stop_program) {
            printf("> ");
            fflush(stdout);
        } else {
            break;  // 如果stop_program被设置，退出循环
        }
    }
    
    return NULL;
}

/* ========================= 主控制循环 ========================= */

static void run_control_loop(void)
{
    int cycle_count = 0;
    double time = 0.0;
    pthread_t cmd_thread;
    
    /* 启动命令处理线程 */
    if (pthread_create(&cmd_thread, NULL, command_thread, NULL) != 0) {
        printf("错误: 无法创建命令线程\n");
        return;
    }
    
    printf("========================================\n");
    printf("开始主循环（CSP周期同步位置模式）\n");
    printf("输入 'help' 查看可用命令\n");
    printf("状态信息每2.5秒更新一次，不影响命令输入\n");
    printf("========================================\n\n");
    
    while (!stop_program) {
        ecx_send_processdata(&ctx);
        wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        cycle_count++;
        
        /* 检查stop_program标志，确保能及时退出 */
        if (stop_program) {
            break;
        }
        
        if (wkc >= expectedWKC) {
            /* 处理每个电机 */
            for (int i = 0; i < motor_count; i++) {
                update_motor_status(&motors[i]);
                
                /* 在READY_TO_SWITCH_ON或更早状态就设置模式和参数（只设置一次） */
                if ((motors[i].cia402_state == STATE_READY_TO_SWITCH_ON ||
                     motors[i].cia402_state == STATE_SWITCHED_ON ||
                     motors[i].cia402_state == STATE_OPERATION_ENABLED) && 
                    !motor_enabled_safe[i]) {
                    /* 首次进入使能流程，设置模式和参数 */
                    /* CSP模式（模式8）：周期同步位置模式，不需要New Setpoint命令 */
                    set_motor_mode_pdo(&motors[i], MODE_CSP);
                    /* CSP模式也建议设置Profile参数（速度、加速度、减速度） */
                    static int params_set[EC_MAXSLAVE] = {0};
                    if (!params_set[motors[i].slave_num]) {
                        set_profile_velocity_sdo(&motors[i], motors[i].profile_velocity);
                        set_profile_acceleration_sdo(&motors[i], DEFAULT_PROFILE_ACCEL);
                        set_profile_deceleration_sdo(&motors[i], DEFAULT_PROFILE_DECEL);
                        params_set[motors[i].slave_num] = 1;
                    }
                    /* 通过PDO设置其他参数 */
                    set_max_torque_pdo(&motors[i], motors[i].max_torque);
                }
                
                enable_motor(&motors[i]);
                
                /* 标记已使能（只打印一次） */
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED && !motor_enabled_safe[i]) {
                    motor_enabled_safe[i] = 1;
                }
                
                /* 只在首次使能时打印消息 */
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED && 
                    motor_enabled_safe[i] && 
                    !motor_enabled_printed[motors[i].slave_num]) {
                    motor_enabled_printed[motors[i].slave_num] = 1;
                    const char *mode_name = (motors[i].mode_display == MODE_CSP) ? 
                        "CSP (Cyclic Synchronous Position)" : 
                        (motors[i].mode_display == MODE_PROFILE_POSITION) ? 
                        "Profile Position" : "Unknown";
                    printf("✓ 电机%d已使能，模式=%d (%s)，状态字=0x%04X\n", 
                           motors[i].slave_num, motors[i].mode_display, mode_name, motors[i].status_word);
                }
                
                /* 调试：如果电机未使能，输出状态信息（每5秒一次） */
                static int debug_count = 0;
                if (debug_count++ % 10000 == 0 && motors[i].cia402_state != STATE_OPERATION_ENABLED) {
                    printf("[调试] 电机%d未使能: 状态=%d, 状态字=0x%04X\n", 
                           motors[i].slave_num, motors[i].cia402_state, motors[i].status_word);
                }
                
                /* 处理位置重置请求 */
                if (reset_position_state[motors[i].slave_num] != 0) {
                    if (motors[i].cia402_state == STATE_OPERATION_ENABLED) {
                        int32_t old_pos = motors[i].actual_position;
                        int ret = reset_motor_position(&motors[i]);
                        if (ret == 1) {
                            /* 重置完成 - 需要再次读取位置以获取最新值 */
                            update_motor_status(&motors[i]);
                            int32_t new_pos = motors[i].actual_position;
                            printf("✓ 电机%d编码器位置已重置: %d -> %d\n", 
                                   motors[i].slave_num, old_pos, new_pos);
                            /* 同时重置轨迹规划器 */
                            int slave_idx = motors[i].slave_num;
                            trajectory[slave_idx].target_position = 0;
                            trajectory[slave_idx].current_position = 0;
                            trajectory[slave_idx].active = 0;
                            last_target_positions[slave_idx] = 0;
                            setpoint_state[slave_idx] = 0;
                        }
                        /* ret == 0 表示还在重置序列中，继续执行 */
                    } else {
                        /* 电机未使能，无法重置位置 - 重置状态机 */
                        reset_position_state[motors[i].slave_num] = 0;
                        // 暂时禁用警告信息
                        // printf("⚠️  电机%d未使能，无法重置编码器位置\n", motors[i].slave_num);
                    }
                }
                
                /* 轨迹规划：每个周期更新轨迹规划器，逐步接近目标位置 */
                /* 只要电机处于OPERATION_ENABLED状态，就执行轨迹规划（不依赖motor_enabled_safe标志） */
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED) {
                    int slave_idx = motors[i].slave_num;
                    trajectory_planner_t *traj = &trajectory[slave_idx];
                    
                    /* 更新轨迹规划器（计算本次周期的目标位置） */
                    update_trajectory_planner(&motors[i]);
                    
                    /* 确保模式持续通过PDO设置（CSP模式需要持续设置） */
                    if (motors[i].mode_of_operation == MODE_CSP) {
                        set_motor_mode_pdo(&motors[i], MODE_CSP);
                    }
                    
                    /* 只有在轨迹规划激活时才发送新的目标位置 */
                    if (traj->active) {
                        /* 轨迹规划激活中：发送规划位置 */
                        int32_t planned_pos = traj->current_position;
                        
                        /* 写入目标位置到PDO（每个周期都写入，确保位置同步） */
                        set_target_position_pdo(&motors[i], planned_pos);
                        
                        /* CSP模式：不需要New Setpoint命令，目标位置变化会自动触发运动 */
                        if (motors[i].mode_of_operation == MODE_CSP) {
                            /* CSP模式只需要保持ENABLE_OPERATION控制字 */
                            write_u16(motors[i].outputs, motors[i].offset_control_word, CW_ENABLE_OPERATION);
                            last_target_positions[slave_idx] = planned_pos;
                        } else {
                            /* 其他模式：使用enable_motor函数 */
                            enable_motor(&motors[i]);
                        }
                    } else {
                        /* 轨迹规划未激活时：仍然发送当前位置作为目标（保持位置） */
                        int32_t current_target = motors[i].target_position;
                        set_target_position_pdo(&motors[i], current_target);
                        /* CSP模式：保持使能状态 */
                        if (motors[i].mode_of_operation == MODE_CSP) {
                            write_u16(motors[i].outputs, motors[i].offset_control_word, CW_ENABLE_OPERATION);
                        } else {
                            enable_motor(&motors[i]);
                        }
                    }
                }
                
                /* 安全检查：如果已使能但位置误差过大，禁用电机 */
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED && motor_enabled_safe[i]) {
                    int32_t pos_error = (motors[i].target_position > motors[i].actual_position) ?
                        (motors[i].target_position - motors[i].actual_position) :
                        (motors[i].actual_position - motors[i].target_position);
                    
                    if (pos_error > MAX_POSITION_ERROR) {
                        // 暂时禁用警告信息（但保持安全功能）
                        // printf("⚠️  警告: 电机%d位置误差过大 (%d)，禁用电机以确保安全\n",
                        //        motors[i].slave_num, pos_error);
                        write_u16(motors[i].outputs, motors[i].offset_control_word, CW_DISABLE_VOLTAGE);
                        motor_enabled_safe[i] = 0;
                        // 注意：不重置 motor_enabled_printed，避免重新使能时重复打印
                    }
                }
            }
            
            /* 每5000个周期（约2.5秒，2000Hz）输出一次状态（减少打印频率，避免干扰输入） */
            if (cycle_count % 5000 == 0) {
                printf("\n[%.1fs] ", time);
                for (int i = 0; i < motor_count; i++) {
                    int slave_idx = motors[i].slave_num;
                    int32_t target = trajectory[slave_idx].active ? 
                        trajectory[slave_idx].target_position : motors[i].target_position;
                    printf("M%d:%d/%d%s  ", 
                           motors[i].slave_num,
                           motors[i].actual_position,
                           target,
                           motors[i].position_reached ? "✓" : "");
                }
                printf("(输入'status'查看详细状态, 'help'查看帮助)\n");
                printf("> ");
                fflush(stdout);
            }
            
            time += CYCLE_TIME_US / 1000000.0;
        }
        
        /* 使用usleep，但如果stop_program被设置，立即退出 */
        if (!stop_program) {
            usleep(CYCLE_TIME_US);
        }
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
    printf("SOEM SEA 十电机同步位置控制\n");
    printf("========================================\n\n");
    
    if (init_ethercat(argv[1]) != 0) {
        return -1;
    }
    
    init_motors();
    
    if (switch_to_operational_state() != 0) {
        return -1;
    }
    
    printf("等待系统稳定（2秒）...\n");
    usleep(2000000);
    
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

