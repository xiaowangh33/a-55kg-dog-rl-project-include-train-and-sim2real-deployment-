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
 *  set <motor_id> <position>        - 设置指定电机的目标位置（编码器计数，1-12）
 *  setangle <motor_id> <angle>       - 设置指定电机的目标角度（度，1-12）
 *  setall <position>                 - 同时设置所有电机的目标位置（编码器计数）
 *  setallangle <angle>               - 同时设置所有电机的目标角度（度）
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
#include <sys/select.h>
#include <time.h>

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
/* BISS C编码器相关对象字典（根据SEA.xml文件） */
#define OBJ_FAST_REFERENCE       0x2005  // Fast Reference (用于快速位置参考/零点设置)
#define OBJ_HOME_OFFSET          0x607C  // Home offset (CiA-402标准，根据SEA.xml)
#define OBJ_HOMING_METHOD        0x6098  // Homing method (回零方式，值35=设置机械零位，根据SEA文档)
#define OBJ_MULTITURN_RESET      0x2004  // 多圈计数器重置（可能不存在，保留作为备选）
#define OBJ_ENCODER_RESET        0x2006  // 编码器重置（可能不存在，保留作为备选）

/* 归零方式常量（根据SEA文档，对象6098h的值） */
#define HOMING_METHOD_SET_MECHANICAL_ZERO  35  // 设置机械零位（将当前位置设置为零位）

/* CiA-402 模式 */
#define MODE_PROFILE_POSITION  1
#define MODE_PROFILE_VELOCITY  3
#define MODE_PROFILE_TORQUE    4
#define MODE_HOMING           6  // Homing Mode（回零模式）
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
#define DEFAULT_PROFILE_VELOCITY   70000   // 默认速度（降低速度，更安全）
#define DEFAULT_PROFILE_ACCEL      50000   // 默认加速度 (counts/s²)
#define DEFAULT_PROFILE_DECEL      50000   // 默认减速度 (counts/s²)
#define DEFAULT_MAX_TORQUE         1000     // 默认最大力矩c
#define POSITION_TOLERANCE         2000    // 位置容差（认为到达目标）
#define MAX_POSITION_ERROR         1000000 // 最大允许位置误差（安全保护）

/* 轨迹规划参数 */
#define TRAJ_MAX_VELOCITY_COUNTS_PER_SEC  50000   // 轨迹规划最大速度 (counts/s) - 提高速度
// 每个周期最大位置增量计算：速度(counts/s) * 周期时间(s)
// = 50000 * (500/1000000) = 25 counts/cycle
#define TRAJ_MAX_INCREMENT_PER_CYCLE      25      // 每个周期最大位置增量 (counts/cycle) - 提高速度

/* ========================= 全局变量 ========================= */

static uint8 IOmap[4096];
static int expectedWKC;
static volatile int wkc;
static volatile int stop_program = 0;
static ecx_contextt ctx;

/* 位置限位配置结构 */
typedef struct {
    int32_t initial_position;  // 初始位置（上电通信完成后编码器反馈的初始位置）
    int32_t min_limit;        // 最小限位（相对于初始位置）
    int32_t max_limit;          // 最大限位（相对于初始位置）
    int enabled;                // 是否启用限位
    int initial_position_set;   // 初始位置是否已设置（1=已设置，0=未设置）
} position_limit_t;

/* 角度转换常量 */
#define COUNTS_PER_DEGREE 4369.0  // 4369计数 = 1度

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
    int32_t target_velocity;      // 目标速度（发送的速度命令）
    int32_t actual_velocity;      // 实际速度（通过位置变化计算）
    int32_t last_position;        // 上次位置（用于计算速度）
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

/* 位置限位配置（每个从站的限位信息） */
static position_limit_t position_limits[EC_MAXSLAVE] = {0};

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
    
    /* 计算实际速度（通过位置变化，单位：counts/s） */
    static double last_update_time[EC_MAXSLAVE] = {0};
    static int first_update[EC_MAXSLAVE] = {1};
    static int cycle_count_static = 0;
    cycle_count_static++;
    double current_time = (double)cycle_count_static * 0.0005;  // 假设周期为500us
    if (!first_update[motor->slave_num]) {
        double dt = current_time - last_update_time[motor->slave_num];
        if (dt > 0.0001) {  // 避免除零，至少0.1ms
            int32_t pos_diff = motor->actual_position - motor->last_position;
            motor->actual_velocity = (int32_t)(pos_diff / dt);
        }
    } else {
        first_update[motor->slave_num] = 0;
        motor->actual_velocity = 0;
    }
    motor->last_position = motor->actual_position;
    last_update_time[motor->slave_num] = current_time;
    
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
    /* 首先检查故障状态 */
    if (motor->status_word & 0x0008) {
        /* bit 3 = 1: Fault */
        motor->cia402_state = STATE_FAULT;
        motor->fault = 1;
    } 
    /* 然后检查bit 6 (Switch on disabled) - 优先级较高 */
    else if ((motor->status_word & 0x0040) != 0) {
        /* bit 6 = 1: Switch on disabled (注意：0x02D0的bit 6=1，表示SWITCH_ON_DISABLED) */
        /* 注意：0x02D0 = 0b0000 0010 1101 0000，bit 6=1，需要从该状态开始使能流程 */
        motor->cia402_state = STATE_SWITCH_ON_DISABLED;
        motor->fault = 0;
    } 
    /* 然后检查bit 2 (Operation enabled) - 最可靠的使能状态判断 */
    else if ((motor->status_word & 0x0004) != 0) {
        /* bit 2 = 1: Operation enabled */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    }
    /* 最后检查其他状态 */
    else if ((motor->status_word & 0x004F) == 0x0000) {
        /* bit[0:6] = 000 0000: Not ready to switch on */
        motor->cia402_state = STATE_NOT_READY;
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
            /* 注意：0x02D0虽然bit 4,5,6,10都可能是1，但如果bit 2=1，则表示已使能 */
            motor->cia402_state = STATE_OPERATION_ENABLED;
            motor->fault = 0;
        } else if ((motor->status_word & 0x0040) != 0) {
            /* bit 6 = 1: Switch on disabled */
            /* 注意：0x02D0 = 0b0000001011010000，bit 6=1表示SWITCH_ON_DISABLED */
            motor->cia402_state = STATE_SWITCH_ON_DISABLED;
            motor->fault = 0;
        } else {
            /* 分析状态字的低7位（bit[0:6]）来确定状态 */
            uint16_t state_bits = motor->status_word & 0x006F;
            if (state_bits == 0x0021 || state_bits == 0x0031) {
                /* bit[0:6] = 001 0001 或 001 1001: Ready to switch on */
                motor->cia402_state = STATE_READY_TO_SWITCH_ON;
                motor->fault = 0;
            } else if (state_bits == 0x0023 || state_bits == 0x0033) {
                /* bit[0:6] = 001 0011 或 001 1011: Switched on */
                motor->cia402_state = STATE_SWITCHED_ON;
                motor->fault = 0;
            } else if (state_bits == 0x0027 || state_bits == 0x0037 || state_bits == 0x0237) {
                /* bit[0:6] = 001 0111 或 011 0111 或 010 0111: Operation enabled */
                motor->cia402_state = STATE_OPERATION_ENABLED;
                motor->fault = 0;
            } else if ((state_bits & 0x0040) != 0) {
                /* bit 6 = 1: Switch on disabled */
                motor->cia402_state = STATE_SWITCH_ON_DISABLED;
                motor->fault = 0;
            } else {
                /* 默认尝试使能流程：假设在READY_TO_SWITCH_ON或SWITCHED_ON状态 */
                if ((state_bits & 0x0021) || (state_bits & 0x0020)) {
                    motor->cia402_state = STATE_READY_TO_SWITCH_ON;
                } else {
                    motor->cia402_state = STATE_SWITCHED_ON;
                }
                motor->fault = 0;
            }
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

/* 初始化位置限位配置（根据四足机器狗的关节配置） */
static void init_position_limits(void)
{
    /* 初始化所有限位为禁用状态 */
    for (int i = 0; i < EC_MAXSLAVE; i++) {
        position_limits[i].enabled = 0;
        position_limits[i].initial_position = 0;
        position_limits[i].min_limit = 0;
        position_limits[i].max_limit = 0;
        position_limits[i].initial_position_set = 0;  // 初始位置尚未设置
    }
    
    /* 根据从站编号配置限位（从站编号从1开始） */
    /* 四个髋关节：初始位置 ± 200000 */
    position_limits[1].enabled = 1;   // 左前腿髋关节
    position_limits[1].min_limit = -200000;
    position_limits[1].max_limit = 200000;
    
    position_limits[12].enabled = 1;  // 右前腿髋关节
    position_limits[12].min_limit = -200000;
    position_limits[12].max_limit = 200000;
    
    position_limits[6].enabled = 1;   // 左后腿髋关节
    position_limits[6].min_limit = -200000;
    position_limits[6].max_limit = 200000;
    
    position_limits[9].enabled = 1;   // 右后腿髋关节
    position_limits[9].min_limit = -200000;
    position_limits[9].max_limit = 200000;
    
    /* 左前腿：大腿(从站3)和小腿(从站2) */
    position_limits[3].enabled = 1;   // 左前腿大腿关节
    position_limits[3].min_limit = 0;
    position_limits[3].max_limit = 800000;
    
    position_limits[2].enabled = 1;   // 左前腿小腿关节
    position_limits[2].min_limit = -600000;
    position_limits[2].max_limit = 0;
    
    /* 右前腿：大腿(从站10)和小腿(从站11) */
    position_limits[10].enabled = 1;  // 右前腿大腿关节
    position_limits[10].min_limit = 0;
    position_limits[10].max_limit = 800000;
    
    position_limits[11].enabled = 1;  // 右前腿小腿关节
    position_limits[11].min_limit = 0;
    position_limits[11].max_limit = 600000;
    
    /* 左后腿：大腿(从站4)和小腿(从站5) */
    position_limits[4].enabled = 1;   // 左后腿大腿关节
    position_limits[4].min_limit = 0;
    position_limits[4].max_limit = 800000;
    
    position_limits[5].enabled = 1;   // 左后腿小腿关节
    position_limits[5].min_limit = 0;
    position_limits[5].max_limit = 600000;
    
    /* 右后腿：大腿(从站7)和小腿(从站8) */
    position_limits[7].enabled = 1;   // 右后腿大腿关节
    position_limits[7].min_limit = -800000;
    position_limits[7].max_limit = 0;
    
    position_limits[8].enabled = 1;   // 右后腿小腿关节
    position_limits[8].min_limit = -600000;
    position_limits[8].max_limit = 0;
}

/* 设置电机的初始位置（在通信建立后、读取到编码器反馈时调用） */
static void set_motor_initial_position(int motor_id, int32_t initial_position)
{
    if (motor_id >= 1 && motor_id < EC_MAXSLAVE) {
        position_limits[motor_id].initial_position = initial_position;
        position_limits[motor_id].initial_position_set = 1;  // 标记初始位置已设置
    }
}

/* 检查并限制目标位置范围（在设置目标位置时调用） */
static int32_t apply_position_limit(int motor_id, int32_t target_position)
{
    if (motor_id < 1 || motor_id >= EC_MAXSLAVE) {
        return target_position;
    }
    
    position_limit_t *limit = &position_limits[motor_id];
    
    /* 如果限位未启用，直接返回原值 */
    if (!limit->enabled) {
        return target_position;
    }
    
    /* 如果初始位置尚未设置（通信未完成或编码器未读取），不应用限位 */
    if (!limit->initial_position_set) {
        return target_position;
    }
    
    /* 计算相对于初始位置的偏移 */
    int32_t offset = target_position - limit->initial_position;
    
    /* 应用限位 */
    if (offset < limit->min_limit) {
        /* 超出最小限位，限制到最小限位 */
        return limit->initial_position + limit->min_limit;
    } else if (offset > limit->max_limit) {
        /* 超出最大限位，限制到最大限位 */
        return limit->initial_position + limit->max_limit;
    }
    
    /* 在限位范围内，返回原值 */
    return target_position;
}

/* 计算角度（以初始位置为0度，4369cnt为1度）
 * 根据从站编号确定角度方向：
 * 同向（角度 = (位置 - 初始位置) / 4369.0）：从站1, 2, 11, 12, 5, 7
 * 反向（角度 = -(位置 - 初始位置) / 4369.0）：从站3, 10, 6, 4, 9, 8
 */
static double calculate_angle(int slave_num, int32_t actual_position)
{
    /* 获取该从站的初始位置 */
    position_limit_t *limit = &position_limits[slave_num];
    
    /* 如果初始位置尚未设置，返回0 */
    if (!limit->initial_position_set) {
        return 0.0;
    }
    
    /* 计算相对于初始位置的偏移 */
    int32_t offset = actual_position - limit->initial_position;
    
    /* 根据从站编号确定方向 */
    int is_reverse = 0;  // 0=同向, 1=反向
    
    switch (slave_num) {
        case 1:  is_reverse = 0; break;  // 同向
        case 2:  is_reverse = 0; break;  // 同向
        case 3:  is_reverse = 1; break;  // 反向
        case 4:  is_reverse = 1; break;  // 反向
        case 5:  is_reverse = 0; break;  // 同向
        case 6:  is_reverse = 1; break;  // 反向
        case 7:  is_reverse = 0; break;  // 同向
        case 8:  is_reverse = 1; break;  // 反向
        case 9:  is_reverse = 1; break;  // 反向
        case 10: is_reverse = 1; break;  // 反向
        case 11: is_reverse = 0; break;  // 同向
        case 12: is_reverse = 0; break;  // 同向
        default: is_reverse = 0; break;  // 默认同向
    }
    
    /* 计算角度（度） */
    double angle = (double)offset / COUNTS_PER_DEGREE;
    
    /* 根据方向调整符号 */
    if (is_reverse) {
        angle = -angle;
    }
    
    return angle;
}

/* 将角度转换为编码器计数（以初始位置为0度，4369cnt为1度）
 * 根据从站编号确定角度方向：
 * 同向（位置 = 初始位置 + 角度 * 4369.0）：从站1, 2, 11, 12, 5, 7
 * 反向（位置 = 初始位置 - 角度 * 4369.0）：从站3, 10, 6, 4, 9, 8
 */
static int32_t angle_to_position(int slave_num, double angle)
{
    /* 获取该从站的初始位置 */
    position_limit_t *limit = &position_limits[slave_num];
    
    /* 如果初始位置尚未设置，返回0 */
    if (!limit->initial_position_set) {
        return 0;
    }
    
    /* 根据从站编号确定方向 */
    int is_reverse = 0;  // 0=同向, 1=反向
    
    switch (slave_num) {
        case 1:  is_reverse = 0; break;  // 同向
        case 2:  is_reverse = 0; break;  // 同向
        case 3:  is_reverse = 1; break;  // 反向
        case 4:  is_reverse = 1; break;  // 反向
        case 5:  is_reverse = 0; break;  // 同向
        case 6:  is_reverse = 1; break;  // 反向
        case 7:  is_reverse = 0; break;  // 同向
        case 8:  is_reverse = 1; break;  // 反向
        case 9:  is_reverse = 1; break;  // 反向
        case 10: is_reverse = 1; break;  // 反向
        case 11: is_reverse = 0; break;  // 同向
        case 12: is_reverse = 0; break;  // 同向
        default: is_reverse = 0; break;  // 默认同向
    }
    
    /* 根据方向调整角度符号 */
    if (is_reverse) {
        angle = -angle;
    }
    
    /* 计算相对于初始位置的偏移（计数） */
    int32_t offset = (int32_t)(angle * COUNTS_PER_DEGREE);
    
    /* 返回绝对位置 */
    return limit->initial_position + offset;
}

/* 检查实际位置是否超出限位范围，如果超出则返回修正后的位置 */
static int32_t check_and_correct_position(int motor_id, int32_t actual_position)
{
    if (motor_id < 1 || motor_id >= EC_MAXSLAVE) {
        return actual_position;
    }
    
    position_limit_t *limit = &position_limits[motor_id];
    
    /* 如果限位未启用，直接返回原值 */
    if (!limit->enabled) {
        return actual_position;
    }
    
    /* 如果初始位置尚未设置（通信未完成或编码器未读取），不应用限位 */
    if (!limit->initial_position_set) {
        return actual_position;
    }
    
    /* 计算相对于初始位置的偏移 */
    int32_t offset = actual_position - limit->initial_position;
    
    /* 检查是否超出限位 */
    if (offset < limit->min_limit) {
        /* 超出最小限位，返回最小限位位置 */
        return limit->initial_position + limit->min_limit;
    } else if (offset > limit->max_limit) {
        /* 超出最大限位，返回最大限位位置 */
        return limit->initial_position + limit->max_limit;
    }
    
    /* 在限位范围内，返回原值 */
    return actual_position;
}

/* 设置轨迹规划目标位置（内部函数，不获取锁，假设调用者已持有锁） */
static void set_trajectory_target_internal(int motor_id, int32_t target_position)
{
    if (motor_id < 1 || motor_id >= EC_MAXSLAVE) return;
    
    /* 注意：限位已经在调用者处应用，这里不再重复应用 */
    /* target_position 已经是限位后的值 */
    
    trajectory_planner_t *traj = &trajectory[motor_id];
    
    /* 查找对应的电机结构（调用者已持有锁） */
    for (int i = 0; i < motor_count; i++) {
        if (motors[i].slave_num == motor_id) {
            /* 设置新的目标位置（已应用限位） */
            traj->target_position = target_position;
            /* 無論軌跡規劃是否激活，都從當前實際位置開始 */
            traj->current_position = motors[i].actual_position;
            traj->active = 1;  // 激活轨迹规划
            break;
        }
    }
}

/* 设置轨迹规划目标位置（用户命令接口，自动处理锁） */
static void set_trajectory_target(int motor_id, int32_t target_position)
{
    if (motor_id < 1 || motor_id >= EC_MAXSLAVE) return;
    
    /* 应用位置限位（在set_trajectory_target_internal中也会应用，但这里先应用以便检查） */
    target_position = apply_position_limit(motor_id, target_position);
    
    /* 尝试获取锁，如果无法获取则跳过（避免死锁） */
    if (pthread_mutex_trylock(&cmd_mutex) == 0) {
        set_trajectory_target_internal(motor_id, target_position);
        pthread_mutex_unlock(&cmd_mutex);
    } else {
        /* 无法获取锁，可能是从已持有锁的上下文中调用，直接调用内部函数 */
        set_trajectory_target_internal(motor_id, target_position);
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

/* 重置BISS C编码器的多圈计数器（使编码器值归零） */
/* 使用Position Offset (0x60B0)方法，不切换模式，只修改编码器值 */
static int reset_encoder_zero(motor_t *motor)
{
    if (!motor) return -1;
    
    int slave_num = motor->slave_num;
    int success = 0;
    
    printf("  [编码器重置] 电机%d: 重置编码器值为0（不切换模式，不驱动电机）...\n", slave_num);
    
    /* 先读取当前位置 */
    update_motor_status(motor);
    int32_t current_pos = motor->actual_position;
    
    printf("  [编码器重置] 电机%d: 当前位置: %d\n", slave_num, current_pos);
    
    /* 使用Position Offset (0x60B0) - CiA-402标准方法 */
    /* 将Position Offset设置为当前位置的负值，使位置反馈变为0 */
    int32_t offset = -current_pos;
    int wkc = ecx_SDOwrite(&ctx, slave_num, OBJ_POSITION_OFFSET, 0x00, FALSE,
                          sizeof(int32_t), &offset, EC_TIMEOUTRXM);
    if (wkc > 0) {
        printf("  [编码器重置] 电机%d: 已通过0x60B0 (Position Offset) 设置位置偏移: %d\n", 
               slave_num, offset);
        success = 1;
    } else {
        printf("  [编码器重置] 电机%d: ❌ Position Offset方法失败 (wkc=%d)\n", slave_num, wkc);
        return -1;
    }
    
    /* 等待几个周期让命令生效 */
    for (int i = 0; i < 10; i++) {
        ecx_send_processdata(&ctx);
        ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        update_motor_status(motor);
        usleep(50000);  // 50ms，给驱动器更多时间处理
    }
    
    /* 重新读取位置，检查是否重置成功 */
    update_motor_status(motor);
    int32_t new_pos = motor->actual_position;
    
    if (abs(new_pos) < 100) {
        printf("  [编码器重置] 电机%d: ✓ 编码器值已归零，当前位置: %d (原位置: %d)\n", 
               slave_num, new_pos, current_pos);
    } else {
        printf("  [编码器重置] 电机%d: 位置变为 %d (原位置: %d)\n", 
               slave_num, new_pos, current_pos);
    }
    
    return success ? 0 : -1;
}

/* 请求重置编码器零点 */
static void request_reset_encoder_zero(int motor_id)
{
    for (int i = 0; i < motor_count; i++) {
        if (motors[i].slave_num == motor_id) {
            reset_encoder_zero(&motors[i]);
            break;
        }
    }
}

/* 使能电机（CiA-402状态机） */
static void enable_motor(motor_t *motor)
{
    if (!motor || !motor->outputs) return;
    
    /* 确保状态是最新的 */
    update_motor_status(motor);
    
    switch (motor->cia402_state) {
        case STATE_FAULT:
            write_u16(motor->outputs, motor->offset_control_word, CW_FAULT_RESET);
            break;
        case STATE_SWITCH_ON_DISABLED:
            /* 从SWITCH_ON_DISABLED到READY_TO_SWITCH_ON：需要发送SHUTDOWN (0x0006) */
            /* 根据CiA-402标准，需要状态字bit 4=1 (Voltage enabled) 和 bit 5=1 (Quick stop) */
            /* 状态字0x02D0 = bit 4(Voltage)=1, bit 5(Quick stop)=1, bit 6(Switch on disabled)=1 */
            /* 持续发送SHUTDOWN命令，直到状态改变 */
            {
                static int debug_print_count[EC_MAXSLAVE] = {0};
                static int cycle_count[EC_MAXSLAVE] = {0};
                
                /* 持续发送SHUTDOWN命令（0x0006），直到状态改变 */
                write_u16(motor->outputs, motor->offset_control_word, CW_SHUTDOWN);
                
                /* 调试信息已禁用 */
            }
            break;
        case STATE_READY_TO_SWITCH_ON:
            write_u16(motor->outputs, motor->offset_control_word, CW_SWITCH_ON);
            /* 调试信息已禁用 */
            break;
        case STATE_SWITCHED_ON:
            /* 从SWITCHED_ON到OPERATION_ENABLED：发送CW_ENABLE_OPERATION (0x000F) */
            write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
            /* 调试信息已禁用 */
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

/* 禁用电机（立即发送DISABLE_VOLTAGE控制字） */
static void disable_motor(motor_t *motor)
{
    if (!motor || !motor->outputs) return;
    write_u16(motor->outputs, motor->offset_control_word, CW_DISABLE_VOLTAGE);
    motor->enabled = 0;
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
    
    for (int i = 1; i <= ctx.slavecount && i <= 12; i++) {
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
    
    /* 参考标准SOEM例程：在ecx_config_map_group后，从站已经在SAFE_OP状态 */
    /* 不需要手动切换，ecx_config_map_group已经处理了状态转换 */
    printf("Step 5: 检查从站状态（ecx_config_map_group后从站应在SAFE_OP）...\n");
    ecx_readstate(&ctx);
    int all_safe_op = 1;
    for (int i = 1; i <= ctx.slavecount && i <= 12; i++) {
        if (ctx.slavelist[i].state != EC_STATE_SAFE_OP) {
            printf("  从站 %d 状态: 0x%02X (期望: 0x04=SAFE_OP)\n", i, ctx.slavelist[i].state);
            all_safe_op = 0;
        }
    }
    if (all_safe_op) {
        printf("✓ 所有从站都在 SAFE_OP 状态\n\n");
    } else {
        printf("⚠️  部分从站不在 SAFE_OP 状态，但将继续...\n\n");
    }
    
    return 0;
}

/* 初始化电机结构 */
static void init_motors(void)
{
    printf("Step 6: 初始化电机结构...\n");
    motor_count = 0;
    
    int max_slaves = (ctx.slavecount < 12) ? ctx.slavecount : 12;
    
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
        /* target_position将在进入OPERATIONAL后设置为当前位置（防止回零） */
        motors[motor_count].target_position = 0;  // 临时值，将在初始化时更新
        motors[motor_count].target_velocity = 0;
        motors[motor_count].actual_velocity = 0;
        motors[motor_count].last_position = 0;
        motors[motor_count].mode_of_operation = MODE_CSP;  // 使用CSP模式（周期同步位置）
        motors[motor_count].profile_velocity = DEFAULT_PROFILE_VELOCITY;
        motors[motor_count].max_torque = DEFAULT_MAX_TORQUE;
        motors[motor_count].position_reached = 0;
        
                    /* 初始化状态变量 */
                    last_target_positions[i] = 0;
                    setpoint_state[i] = 0;
                    /* 初始化轨迹规划器（位置将在进入OPERATIONAL后设置为当前位置） */
                    trajectory[i].target_position = 0;
                    trajectory[i].current_position = 0;
                    trajectory[i].active = 0;
        
        printf("从站 %d: 输入=%d字节, 输出=%d字节\n", i, 
               motors[motor_count].input_size, motors[motor_count].output_size);
        
        motor_count++;
    }
    
    printf("✓ 共初始化 %d 个电机\n\n", motor_count);
}

/* 切换到OPERATIONAL状态（参考标准SOEM例程ec_sample.c） */
static int switch_to_operational_state(void)
{
    printf("Step 7: 切换到OPERATIONAL状态（参考标准SOEM例程）...\n");
    
    for (int i = 1; i <= ctx.slavecount && i <= 12; i++) {
        ctx.slavelist[i].state = EC_STATE_SAFE_OP;
        ecx_writestate(&ctx, i);
    }
    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
    ecx_readstate(&ctx);
    usleep(100000);
    printf("✓ 已进入 SAFE_OP 状态\n\n");
    
    printf("Step 8: 切换到 OPERATIONAL 状态（参考标准SOEM例程）...\n");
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
    printf("  set <motor_id> <position>  - 设置电机目标位置（编码器计数）\n");
    printf("                               例: set 1 1000      (电机1移动到1000计数)\n");
    printf("  setangle <motor_id> <angle> - 设置电机目标角度（度）\n");
    printf("                               例: setangle 1 10.5 (电机1移动到10.5度)\n");
    /* 限位功能已暂时禁用
    if (MOTOR_WITH_LIMIT >= 1 && MOTOR_WITH_LIMIT <= 10) {
        printf("                               注意: 电机%d位置限位范围: %d ~ %d\n", 
               MOTOR_WITH_LIMIT, POS_LIMIT_MIN, POS_LIMIT_MAX);
    }
    */
    printf("  setall <position>          - 所有电机同时移动到相同位置（编码器计数）\n");
    printf("                               例: setall 500      (所有电机移动到500计数)\n");
    printf("  setallangle <angle>         - 所有电机同时移动到相同角度（度）\n");
    printf("                               例: setallangle 10.5 (所有电机移动到10.5度)\n");
    printf("  home                       - 所有电机回到零位（位置0）\n");
    printf("  reset <motor_id>           - 重置指定电机的编码器位置为0\n");
    printf("                               例: reset 1  (重置电机1的编码器位置)\n");
    printf("  resetall                   - 重置所有电机的编码器位置为0\n");
    printf("  zeroencoder <motor_id>     - 重置指定电机的BISS C编码器多圈计数器（使编码器值归零）\n");
    printf("                               例: zeroencoder 1  (电机1的编码器归零)\n");
    printf("  zeroencoderall             - 重置所有电机的BISS C编码器多圈计数器\n");
    printf("  enable <motor_id>          - 使能指定电机（状态机会自动转换）\n");
    printf("                               例: enable 1  (使能电机1)\n");
    printf("  enableall                  - 使能所有电机\n");
    printf("  disable <motor_id>         - 禁用指定电机（立即断电）\n");
    printf("                               例: disable 1  (禁用电机1)\n");
    printf("  disableall                 - 禁用所有电机\n");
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
        printf("  实际速度: %d counts/s\n", motors[i].actual_velocity);
        /* 速度控制已移除：只保留位置控制，速度由驅動器根據Profile參數自動處理 */
        printf("  实际力矩: %d (绝对值: %d)\n", motors[i].actual_torque, 
               (motors[i].actual_torque < 0) ? -motors[i].actual_torque : motors[i].actual_torque);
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
    
    /* 允许线程被取消 */
    pthread_setcancelstate(PTHREAD_CANCEL_ENABLE, NULL);
    pthread_setcanceltype(PTHREAD_CANCEL_DEFERRED, NULL);
    
    print_help();
    printf("> ");
    fflush(stdout);
    
    while (!stop_program) {
        /* 使用完全阻塞的fgets，不設置超時，確保用戶可以完整輸入命令 */
        /* 在讀取前先獲取互斥鎖，防止周期性輸出打斷輸入 */
        pthread_mutex_lock(&cmd_mutex);
        
        /* 顯示提示符 */
        printf("> ");
        fflush(stdout);
        
        /* 保持鎖，直到讀取完成，確保用戶輸入時不會被輸出打斷 */
        /* 使用完全阻塞的fgets讀取完整行（阻塞直到收到換行符） */
        /* 注意：fgets會阻塞，但不會持有鎖，所以我們需要在讀取前釋放鎖 */
        pthread_mutex_unlock(&cmd_mutex);
        
        /* 讀取輸入（阻塞操作，不會持有鎖） */
        if (fgets(line, sizeof(line), stdin) == NULL) {
            if (stop_program || feof(stdin)) break;
            continue;
        }
        
        /* 讀取完成後立即獲取鎖，防止輸出打斷命令處理 */
        pthread_mutex_lock(&cmd_mutex);
        
        /* 讀取完成後，處理命令 */
        /* 移除换行符 */
        size_t len = strlen(line);
        if (len > 0 && line[len-1] == '\n') {
            line[len-1] = '\0';
        }
        if (len > 0 && line[len-1] == '\r') {
            line[len-1] = '\0';
        }
        
        if (strlen(line) == 0) {
            pthread_mutex_unlock(&cmd_mutex);
            continue;  /* 空行，繼續等待輸入 */
        }
        
        if (sscanf(line, "%s", cmd) != 1) {
            pthread_mutex_unlock(&cmd_mutex);
            continue;  /* 無法解析命令，繼續等待輸入 */
        }
        
        /* 已經持有鎖，處理命令 */
        if (strcmp(cmd, "set") == 0) {
            /* 编码器计数输入 */
            int parsed = sscanf(line, "%s %d %" SCNd32, cmd, &motor_id, &position);
            if (parsed == 3) {
                if (motor_id >= 1 && motor_id <= motor_count) {
                    int idx = motor_id - 1;
                    int slave_num = motors[idx].slave_num;
                    /* 在互斥锁保护下读取当前位置 */
                    int32_t current_pos = motors[idx].actual_position;
                    /* 应用限位检查 */
                    int32_t original_position = position;
                    int32_t limited_position = apply_position_limit(slave_num, position);
                    
                    /* 使用軌跡規劃器平滑移動到目標位置 */
                    motors[idx].target_position = limited_position;
                    set_trajectory_target_internal(slave_num, limited_position);
                    
                    /* 验证轨迹规划器是否已激活 */
                    int slave_idx = slave_num;
                    trajectory_planner_t *traj = &trajectory[slave_idx];
                    
                    /* 显示设置信息，如果被限位则提示 */
                    if (limited_position != original_position) {
                        printf("\n✓ 设置电机 %d 目标位置: %d -> %d (已应用限位，原目标: %d)\n", 
                               motor_id, original_position, limited_position, original_position);
                        if (position_limits[slave_num].initial_position_set) {
                            int32_t min_abs = position_limits[slave_num].initial_position + 
                                              position_limits[slave_num].min_limit;
                            int32_t max_abs = position_limits[slave_num].initial_position + 
                                              position_limits[slave_num].max_limit;
                            printf("  限位范围: [%d, %d] (初始位置: %d)\n",
                                   min_abs, max_abs, position_limits[slave_num].initial_position);
                        }
                    } else {
                        printf("\n✓ 设置电机 %d 目标位置: %d (当前位置: %d，将通过轨迹规划匀速到达)\n", 
                               motor_id, limited_position, current_pos);
                        printf("  [调试] 轨迹规划器状态: active=%d, target=%d, current=%d\n",
                               traj->active, traj->target_position, traj->current_position);
                    }
                    fflush(stdout);  // 立即刷新输出，确保消息显示
                } else {
                    printf("\n错误: 电机ID必须在1-%d之间\n", motor_count);
                    fflush(stdout);
                }
            } else {
                printf("\n错误: 用法 - set <motor_id> <position>\n");
                printf("  示例: set 1 1000        (设置电机1的目标位置为1000计数)\n");
                fflush(stdout);
            }
        }
        else if (strcmp(cmd, "setangle") == 0) {
            /* 角度输入 */
            int motor_id_parsed;
            double angle_value;
            int parsed = sscanf(line, "%s %d %lf", cmd, &motor_id_parsed, &angle_value);
            if (parsed == 3) {
                motor_id = motor_id_parsed;
                
                if (motor_id >= 1 && motor_id <= motor_count) {
                    int idx = motor_id - 1;
                    int slave_num = motors[idx].slave_num;
                    /* 在互斥锁保护下读取当前位置 */
                    int32_t current_pos = motors[idx].actual_position;
                    double current_angle = calculate_angle(slave_num, current_pos);
                    
                    /* 将角度转换为编码器计数 */
                    int32_t position_value = angle_to_position(slave_num, angle_value);
                    
                    /* 应用限位检查 */
                    int32_t original_position = position_value;
                    int32_t limited_position = apply_position_limit(slave_num, position_value);
                    double limited_angle = calculate_angle(slave_num, limited_position);
                    
                    /* 使用軌跡規劃器平滑移動到目標位置 */
                    motors[idx].target_position = limited_position;
                    set_trajectory_target_internal(slave_num, limited_position);
                    
                    /* 验证轨迹规划器是否已激活 */
                    int slave_idx = slave_num;
                    trajectory_planner_t *traj = &trajectory[slave_idx];
                    
                    /* 显示设置信息，如果被限位则提示 */
                    if (limited_position != original_position) {
                        printf("\n✓ 设置电机 %d 目标角度: %.2f° -> %.2f° (已应用限位，原目标: %.2f°)\n", 
                               motor_id, angle_value, limited_angle, angle_value);
                        if (position_limits[slave_num].initial_position_set) {
                            int32_t min_abs = position_limits[slave_num].initial_position + 
                                              position_limits[slave_num].min_limit;
                            int32_t max_abs = position_limits[slave_num].initial_position + 
                                              position_limits[slave_num].max_limit;
                            printf("  限位范围: [%d, %d] (初始位置: %d)\n",
                                   min_abs, max_abs, position_limits[slave_num].initial_position);
                        }
                    } else {
                        printf("\n✓ 设置电机 %d 目标角度: %.2f° (当前角度: %.2f°，将通过轨迹规划匀速到达)\n", 
                               motor_id, angle_value, current_angle);
                        printf("  [调试] 轨迹规划器状态: active=%d, target=%d, current=%d\n",
                               traj->active, traj->target_position, traj->current_position);
                    }
                    fflush(stdout);  // 立即刷新输出，确保消息显示
                } else {
                    printf("\n错误: 电机ID必须在1-%d之间\n", motor_count);
                    fflush(stdout);
                }
            } else {
                printf("\n错误: 用法 - setangle <motor_id> <angle>\n");
                printf("  示例: setangle 1 10.5    (设置电机1的目标角度为10.5度)\n");
                fflush(stdout);
            }
        }
        else if (strcmp(cmd, "setall") == 0) {
            /* 编码器计数输入 */
            if (sscanf(line, "%s %" SCNd32, cmd, &position) == 2) {
                for (int i = 0; i < motor_count; i++) {
                    int slave_num = motors[i].slave_num;
                    /* 应用限位检查 */
                    int32_t limited_position = apply_position_limit(slave_num, position);
                    /* 使用軌跡規劃器平滑移動到目標位置 */
                    motors[i].target_position = limited_position;
                    set_trajectory_target_internal(slave_num, limited_position);
                }
                printf("✓ 设置所有电机目标位置: %d（将通过轨迹规划匀速到达）\n", position);
                fflush(stdout);
            } else {
                printf("错误: 用法 - setall <position>\n");
                printf("  示例: setall 1000     (设置所有电机目标位置为1000计数)\n");
                fflush(stdout);
            }
        }
        else if (strcmp(cmd, "setallangle") == 0) {
            /* 角度输入 */
            double angle_value;
            if (sscanf(line, "%s %lf", cmd, &angle_value) == 2) {
                /* 为每个电机将角度转换为编码器计数 */
                for (int i = 0; i < motor_count; i++) {
                    int slave_num = motors[i].slave_num;
                    int32_t position_value = angle_to_position(slave_num, angle_value);
                    /* 应用限位检查 */
                    position_value = apply_position_limit(slave_num, position_value);
                    /* 使用軌跡規劃器平滑移動到目標位置 */
                    motors[i].target_position = position_value;
                    set_trajectory_target_internal(slave_num, position_value);
                }
                printf("✓ 设置所有电机目标角度: %.2f°（将通过轨迹规划匀速到达）\n", angle_value);
                fflush(stdout);
            } else {
                printf("错误: 用法 - setallangle <angle>\n");
                printf("  示例: setallangle 10.5     (设置所有电机目标角度为10.5度)\n");
                fflush(stdout);
            }
        }
        else if (strcmp(cmd, "home") == 0) {
            for (int i = 0; i < motor_count; i++) {
                /* 使用軌跡規劃器平滑移動到零位 */
                motors[i].target_position = 0;
                set_trajectory_target_internal(motors[i].slave_num, 0);
            }
            printf("✓ 所有电机回到零位（将通过轨迹规划匀速到达）\n");
            fflush(stdout);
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
        else if (strcmp(cmd, "zeroencoder") == 0) {
            if (sscanf(line, "%s %d", cmd, &motor_id) == 2) {
                if (motor_id >= 1 && motor_id <= motor_count) {
                    request_reset_encoder_zero(motor_id);
                } else {
                    printf("错误: 电机ID必须在1-%d之间\n", motor_count);
                }
            } else {
                printf("错误: 用法 - zeroencoder <motor_id>\n");
            }
        }
        else if (strcmp(cmd, "zeroencoderall") == 0) {
            for (int i = 0; i < motor_count; i++) {
                reset_encoder_zero(&motors[i]);
            }
            printf("✓ 已请求重置所有电机的BISS C编码器多圈计数器\n");
        }
        else if (strcmp(cmd, "enable") == 0) {
            if (sscanf(line, "%s %d", cmd, &motor_id) == 2) {
                if (motor_id >= 1 && motor_id <= motor_count) {
                    int idx = motor_id - 1;
                    /* 更新状态 */
                    update_motor_status(&motors[idx]);
                    /* 确保模式正确设置 */
                    set_motor_mode_pdo(&motors[idx], MODE_CSP);
                    /* 强制尝试使能 */
                    enable_motor(&motors[idx]);
                    /* 立即发送PDO */
                    ecx_send_processdata(&ctx);
                    usleep(1000);  // 等待1ms
                    ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
                    update_motor_status(&motors[idx]);
                    /* 打印状态信息 */
                    const char *state_name = "";
                    switch (motors[idx].cia402_state) {
                        case STATE_NOT_READY: state_name = "NOT_READY"; break;
                        case STATE_SWITCH_ON_DISABLED: state_name = "SW_DIS"; break;
                        case STATE_READY_TO_SWITCH_ON: state_name = "READY"; break;
                        case STATE_SWITCHED_ON: state_name = "SW_ON"; break;
                        case STATE_OPERATION_ENABLED: state_name = "ENABLED"; break;
                        case STATE_FAULT: state_name = "FAULT"; break;
                        default: state_name = "UNKNOWN"; break;
                    }
                    uint16_t cw = read_u16(motors[idx].outputs, motors[idx].offset_control_word);
                    printf("✓ 电机%d使能尝试完成\n", motor_id);
                    printf("  当前状态: %s (状态字=0x%04X, 控制字=0x%04X, 模式显示=%d)\n", 
                           state_name, motors[idx].status_word, cw, motors[idx].mode_display);
                    if (motors[idx].cia402_state == STATE_OPERATION_ENABLED) {
                        printf("  ✓ 电机已成功使能！\n");
                    } else {
                        printf("  提示: 状态机会继续自动尝试使能，使用 'status' 查看最新状态\n");
                    }
                } else {
                    printf("错误: 电机ID必须在1-%d之间\n", motor_count);
                }
            } else {
                printf("错误: 用法 - enable <motor_id>\n");
            }
        }
        else if (strcmp(cmd, "enableall") == 0) {
            for (int i = 0; i < motor_count; i++) {
                update_motor_status(&motors[i]);
                set_motor_mode_pdo(&motors[i], MODE_CSP);
                enable_motor(&motors[i]);
            }
            ecx_send_processdata(&ctx);
            usleep(1000);
            ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
            printf("✓ 所有电机使能尝试完成（状态机会继续自动转换）\n");
            printf("  提示: 使用 'status' 命令查看电机状态\n");
        }
        else if (strcmp(cmd, "disable") == 0) {
            if (sscanf(line, "%s %d", cmd, &motor_id) == 2) {
                if (motor_id >= 1 && motor_id <= motor_count) {
                    int idx = motor_id - 1;
                    disable_motor(&motors[idx]);
                    ecx_send_processdata(&ctx);  // 立即发送PDO
                    printf("✓ 电机%d已禁用（已发送DISABLE_VOLTAGE控制字）\n", motor_id);
                } else {
                    printf("错误: 电机ID必须在1-%d之间\n", motor_count);
                }
            } else {
                printf("错误: 用法 - disable <motor_id>\n");
            }
        }
        else if (strcmp(cmd, "disableall") == 0) {
            for (int i = 0; i < motor_count; i++) {
                disable_motor(&motors[i]);
            }
            ecx_send_processdata(&ctx);  // 立即发送PDO
            printf("✓ 所有电机已禁用（已发送DISABLE_VOLTAGE控制字）\n");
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
            return NULL;  // 立即退出命令线程
        }
        else {
            /* 检查是否是数字（可能是用户分两行输入了 set 命令的参数） */
            int maybe_motor_id = 0;
            int maybe_position = 0;
            if (sscanf(line, "%d %d", &maybe_motor_id, &maybe_position) == 2) {
                printf("\n提示: 检测到您可能想使用 'set' 命令\n");
                printf("  请使用: set %d %d\n", maybe_motor_id, maybe_position);
                printf("  注意: 命令和参数必须在一行内输入\n");
            } else if (sscanf(line, "%d", &maybe_motor_id) == 1) {
                printf("\n提示: 检测到您可能想使用 'set' 命令\n");
                printf("  请使用: set <motor_id> <position>\n");
                printf("  注意: 命令和参数必须在一行内输入，例如: set %d 1000\n", maybe_motor_id);
            } else {
                printf("\n未知命令: %s (输入 'help' 查看帮助)\n", cmd);
            }
            fflush(stdout);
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
        
        /* 无论WKC是否满足，都要更新状态和尝试使能电机 */
        for (int i = 0; i < motor_count; i++) {
            update_motor_status(&motors[i]);
            
            /* 初始化时设置目标位置等于实际位置（防止电机移动）- 参考标准SOEM例程 */
            /* 只在首次初始化时设置，避免覆盖用户命令 */
            if (wkc >= expectedWKC) {
                int slave_idx = motors[i].slave_num;
                trajectory_planner_t *traj = &trajectory[slave_idx];
                
                /* 只在轨迹规划器未激活且目标位置为0时，设置为当前位置（仅初始化时） */
                /* 注意：不要重置用户设置的目标位置 */
                static int init_done[EC_MAXSLAVE] = {0};
                if (!traj->active && !init_done[slave_idx]) {
                    int32_t current_pos = motors[i].actual_position;
                    /* 只在目标位置为0时（未初始化），设置为当前位置 */
                    if (motors[i].target_position == 0) {
                        motors[i].target_position = current_pos;
                        traj->target_position = current_pos;
                        traj->current_position = current_pos;
                        traj->active = 0;
                        last_target_positions[slave_idx] = current_pos;
                        init_done[slave_idx] = 1;  // 标记初始化完成
                    } else if (abs(current_pos - motors[i].target_position) < 100) {
                        /* 如果目标位置已经设置且接近当前位置，标记初始化完成 */
                        init_done[slave_idx] = 1;
                    }
                }
            }
            
            /* 在任何状态下都尝试设置模式和参数（如果还未设置） */
            static int params_set[EC_MAXSLAVE] = {0};
            if (!params_set[motors[i].slave_num]) {
                /* 首次设置模式和参数 */
                /* CSP模式（模式8）：周期同步位置模式，不需要New Setpoint命令 */
                set_motor_mode_pdo(&motors[i], MODE_CSP);
                /* CSP模式也建议设置Profile参数（速度、加速度、减速度） */
                if (wkc >= expectedWKC) {
                    set_profile_velocity_sdo(&motors[i], motors[i].profile_velocity);
                    set_profile_acceleration_sdo(&motors[i], DEFAULT_PROFILE_ACCEL);
                    set_profile_deceleration_sdo(&motors[i], DEFAULT_PROFILE_DECEL);
                }
                /* 通过PDO设置其他参数 */
                set_max_torque_pdo(&motors[i], motors[i].max_torque);
                params_set[motors[i].slave_num] = 1;
            }
            
            /* 持续设置模式（确保PDO中模式正确） */
            if (motors[i].mode_of_operation == MODE_CSP) {
                set_motor_mode_pdo(&motors[i], MODE_CSP);
            }
            
            /* 驱动状态机使能电机（每个周期都调用，无论WKC是否满足） */
            /* 在发送位置命令之前先使能电机 */
            enable_motor(&motors[i]);
        }
        
        /* 只有在WKC满足时才发送位置和速度命令 */
        if (wkc >= expectedWKC) {
            /* 处理每个电机的位置和速度命令 */
            for (int i = 0; i < motor_count; i++) {
                
                /* 标记已使能（只打印一次）- 使用互斥锁保护输出 */
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED && !motor_enabled_safe[i]) {
                    motor_enabled_safe[i] = 1;
                    /* 使用trylock，如果無法獲取鎖則跳過輸出，避免打斷用戶輸入 */
                    if (pthread_mutex_trylock(&cmd_mutex) == 0) {
                        printf("✓ 电机%d已使能！状态字=0x%04X\n", 
                               motors[i].slave_num, motors[i].status_word);
                        fflush(stdout);
                        pthread_mutex_unlock(&cmd_mutex);
                    }
                }
                
                /* 只在首次使能时打印消息 - 使用互斥锁保护输出 */
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED && 
                    motor_enabled_safe[i] && 
                    !motor_enabled_printed[motors[i].slave_num]) {
                    motor_enabled_printed[motors[i].slave_num] = 1;
                    /* 使用trylock，如果無法獲取鎖則跳過輸出，避免打斷用戶輸入 */
                    if (pthread_mutex_trylock(&cmd_mutex) == 0) {
                        const char *mode_name = (motors[i].mode_display == MODE_CSP) ? 
                            "CSP (Cyclic Synchronous Position)" : 
                            (motors[i].mode_display == MODE_PROFILE_POSITION) ? 
                            "Profile Position" : "Unknown";
                        printf("✓ 电机%d已使能，模式=%d (%s)，状态字=0x%04X\n", 
                               motors[i].slave_num, motors[i].mode_display, mode_name, motors[i].status_word);
                        fflush(stdout);
                        pthread_mutex_unlock(&cmd_mutex);
                    }
                }
                
                /* 调试信息已禁用，避免干扰命令输入 */
                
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
                
                /* 位置控制：CSP模式使用軌跡規劃器平滑移動到目標位置 */
                int slave_idx = motors[i].slave_num;
                trajectory_planner_t *traj = &trajectory[slave_idx];
                
                /* 確保模式持續通過PDO設置（CSP模式需要持續設置） */
                if (motors[i].mode_of_operation == MODE_CSP) {
                    set_motor_mode_pdo(&motors[i], MODE_CSP);
                }
                
                /* 检查实际位置是否超出限位，如果超出则强制修正 */
                /* 注意：只有在实际位置超出限位时才修正，不要影响用户设置的目标位置 */
                int32_t actual_pos = motors[i].actual_position;
                int32_t corrected_pos = check_and_correct_position(motors[i].slave_num, actual_pos);
                if (corrected_pos != actual_pos) {
                    /* 实际位置超出限位，强制设置目标位置回到边界内 */
                    /* 只有在轨迹规划器未激活或目标位置不在限位范围内时才强制修正 */
                    int32_t target_limited = apply_position_limit(motors[i].slave_num, motors[i].target_position);
                    if (target_limited != motors[i].target_position || !traj->active) {
                        /* 目标位置超出限位或轨迹规划器未激活，强制修正 */
                        motors[i].target_position = corrected_pos;
                        traj->target_position = corrected_pos;
                        traj->current_position = corrected_pos;
                        traj->active = 0;  // 停止轨迹规划，直接使用修正后的位置
                    }
                }
                
                /* 如果軌跡規劃激活，使用規劃位置（逐步接近目標） */
                /* 如果軌跡規劃未激活，直接使用目標位置 */
                int32_t target_pos;
                if (traj->active) {
                    /* 更新軌跡規劃器 */
                    update_trajectory_planner(&motors[i]);
                    /* 使用規劃位置（逐步接近目標） */
                    target_pos = traj->current_position;
                    motors[i].target_position = traj->target_position;  // 更新目標位置為最終目標
                } else {
                    /* 直接使用目標位置 */
                    target_pos = motors[i].target_position;
                }
                
                /* 再次应用限位（确保目标位置在限位范围内） */
                int32_t original_target_pos = target_pos;
                target_pos = apply_position_limit(motors[i].slave_num, target_pos);
                
                /* 如果限位修改了目标位置，需要更新轨迹规划器的目标位置 */
                if (target_pos != original_target_pos && traj->active) {
                    /* 限位修改了目标位置，更新轨迹规划器 */
                    traj->target_position = target_pos;
                    /* 如果当前规划位置超出限位，也需要调整 */
                    int32_t limited_current = apply_position_limit(motors[i].slave_num, traj->current_position);
                    if (limited_current != traj->current_position) {
                        traj->current_position = limited_current;
                    }
                }
                
                /* CSP模式：每個周期都發送目標位置（周期性發送） */
                /* 注意：CSP模式不需要速度命令，驅動器會根據Profile參數自動處理運動 */
                set_target_position_pdo(&motors[i], target_pos);
                
                /* 速度控制已移除：只保留位置控制，速度由驅動器根據Profile參數自動處理 */
                
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED) {
                    /* 电机已使能：保持ENABLE_OPERATION控制字 */
                    write_u16(motors[i].outputs, motors[i].offset_control_word, CW_ENABLE_OPERATION);
                    if (traj->active) {
                        last_target_positions[slave_idx] = target_pos;
                    }
                } else {
                    /* 电机未使能：enable_motor已经在前面被调用，这里确保控制字正确 */
                    /* 注意：enable_motor会发送相应的控制字驱动状态机 */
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
        }
        
        /* 周期性输出（无论wkc是否满足，都要输出，这样可以显示通信状态） */
        if (cycle_count % 5000 == 0 && cycle_count > 0) {
            /* 使用互斥锁保护输出，避免与命令线程的输出冲突 */
            if (pthread_mutex_trylock(&cmd_mutex) == 0) {
                /* 如果wkc不足，先读取一次状态 */
                if (wkc < expectedWKC) {
                    ecx_send_processdata(&ctx);
                    wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
                    if (wkc >= expectedWKC) {
                        for (int i = 0; i < motor_count; i++) {
                            update_motor_status(&motors[i]);
                        }
                    }
                }
                
                /* 每5000个周期（约2.5秒，2000Hz）输出一次状态（减少打印频率，避免干扰输入） */
                printf("\n[%.1fs] 位置反馈: ", time);
                for (int i = 0; i < motor_count; i++) {
                    int slave_idx = motors[i].slave_num;
                    /* 优先使用motors[i].target_position，确保显示正确的目标位置 */
                    int32_t target = motors[i].target_position;
                    if (trajectory[slave_idx].active) {
                        target = trajectory[slave_idx].target_position;
                    }
                    const char *enabled_str = (motors[i].cia402_state == STATE_OPERATION_ENABLED) ? "✓" : "×";
                    const char *active_str = trajectory[slave_idx].active ? "→" : "";
                    
                    /* 显示状态信息 */
                    const char *state_name = "";
                    switch (motors[i].cia402_state) {
                        case STATE_NOT_READY: state_name = "NOT_READY"; break;
                        case STATE_SWITCH_ON_DISABLED: state_name = "SW_DIS"; break;
                        case STATE_READY_TO_SWITCH_ON: state_name = "READY"; break;
                        case STATE_SWITCHED_ON: state_name = "SW_ON"; break;
                        case STATE_OPERATION_ENABLED: state_name = "ENABLED"; break;
                        case STATE_FAULT: state_name = "FAULT"; break;
                        default: state_name = "UNKNOWN"; break;
                    }
                    
                    /* 计算力矩大小（绝对值） */
                    int16_t torque_magnitude = (motors[i].actual_torque < 0) ? 
                        -motors[i].actual_torque : motors[i].actual_torque;
                    /* 计算速度大小（绝对值） */
                    int32_t vel_magnitude = (motors[i].actual_velocity < 0) ? 
                        -motors[i].actual_velocity : motors[i].actual_velocity;
                    
                    /* 计算角度 */
                    double angle = calculate_angle(motors[i].slave_num, motors[i].actual_position);
                    
                    /* 速度控制已移除：只顯示實際速度反饋，不顯示目標速度 */
                    printf("M%d: 位置=%d/%d%s 角度=%.2f° 速度=%d 力矩=%d %s[%s,0x%04X]  ", 
                           motors[i].slave_num,
                           motors[i].actual_position,
                           target,
                           active_str,
                           angle,
                           motors[i].actual_velocity,
                           torque_magnitude,
                           enabled_str,
                           state_name,
                           motors[i].status_word);
                }
                printf("\n> ");
                fflush(stdout);
                pthread_mutex_unlock(&cmd_mutex);
            }
            /* 如果无法获取锁，说明命令线程正在输出，跳过本次周期性输出 */
        }
        
        time += CYCLE_TIME_US / 1000000.0;
        
        /* 使用usleep，但如果stop_program被设置，立即退出 */
        if (!stop_program) {
            /* 将usleep分成多个小段，定期检查stop_program */
            int sleep_remaining = CYCLE_TIME_US;
            while (sleep_remaining > 0 && !stop_program) {
                int sleep_chunk = (sleep_remaining > 1000) ? 1000 : sleep_remaining;
                usleep(sleep_chunk);
                sleep_remaining -= sleep_chunk;
            }
        }
    }
    
    /* 等待命令线程退出，但设置超时避免永久阻塞 */
    /* 取消命令线程，使其从fgets处退出 */
    pthread_cancel(cmd_thread);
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
    
    /* 初始化位置限位配置 */
    init_position_limits();
    
    if (switch_to_operational_state() != 0) {
        return -1;
    }
    
    printf("开始使能流程和位置初始化...\n");
    
    /* 立即开始使能流程：循环执行使能，直到电机使能或达到最大尝试次数 */
    /* 同时读取位置并设置为目标位置，防止电机回零 */
    printf("正在使能电机并初始化位置...\n");
    int valid_wkc_count = 0;
    int enable_attempts = 0;
    const int max_enable_attempts = 100;  // 最多尝试100次（约5秒）
    
    for (int attempt = 0; attempt < max_enable_attempts; attempt++) {
        ecx_send_processdata(&ctx);
        wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        
        if (wkc >= expectedWKC) {
            valid_wkc_count++;
            for (int i = 0; i < motor_count; i++) {
                update_motor_status(&motors[i]);
                
                /* 设置模式和参数 */
                set_motor_mode_pdo(&motors[i], MODE_CSP);
                static int params_set_init[EC_MAXSLAVE] = {0};
                if (!params_set_init[motors[i].slave_num]) {
                    set_profile_velocity_sdo(&motors[i], motors[i].profile_velocity);
                    set_profile_acceleration_sdo(&motors[i], DEFAULT_PROFILE_ACCEL);
                    set_profile_deceleration_sdo(&motors[i], DEFAULT_PROFILE_DECEL);
                    set_max_torque_pdo(&motors[i], motors[i].max_torque);
                    params_set_init[motors[i].slave_num] = 1;
                }
                
                /* 持续驱动状态机使能 */
                enable_motor(&motors[i]);
                
                /* 设置目标位置（如果还未设置）- 参考标准SOEM例程，目标位置应等于实际位置 */
                if (valid_wkc_count == 1) {
                    /* 第一次读取位置，但可能不准确，先不设置目标位置 */
                    /* 等待几次读取后再设置，确保位置读取准确 */
                }
                
                /* 在初始化阶段，多次读取位置以确保稳定（参考标准SOEM例程） */
                if (valid_wkc_count >= 3 && valid_wkc_count <= 10) {
                    /* 继续更新位置，确保读取稳定 */
                    update_motor_status(&motors[i]);
                    int32_t current_pos = motors[i].actual_position;
                    
                    /* 记录初始位置（用于限位计算）- 使用上电通信完成后编码器反馈的实际位置 */
                    static int initial_pos_recorded[EC_MAXSLAVE] = {0};
                    if (!initial_pos_recorded[motors[i].slave_num] && valid_wkc_count == 5) {
                        /* 在第5次有效读取时记录初始位置（此时通信已稳定，编码器反馈可靠） */
                        /* 记录的是实际编码器反馈的位置，不是编码器为零时的位置 */
                        set_motor_initial_position(motors[i].slave_num, current_pos);
                        initial_pos_recorded[motors[i].slave_num] = 1;
                        printf("  电机%d: 初始位置已记录 = %d (编码器反馈值)\n", 
                               motors[i].slave_num, current_pos);
                    }
                    
                    /* 如果目标位置还未设置（为0），或者位置变化很大，更新目标位置 */
                    /* 关键：目标位置应该等于实际位置，防止电机移动 */
                    if (motors[i].target_position == 0 || abs(current_pos - motors[i].target_position) > 100) {
                        motors[i].target_position = current_pos;
                        int slave_idx = motors[i].slave_num;
                        trajectory[slave_idx].target_position = current_pos;
                        trajectory[slave_idx].current_position = current_pos;
                        trajectory[slave_idx].active = 0;
                        last_target_positions[slave_idx] = current_pos;
                        set_target_position_pdo(&motors[i], current_pos);
                        
                        /* 只在第一次設置時打印 */
                        static int pos_init_printed[EC_MAXSLAVE] = {0};
                        if (!pos_init_printed[motors[i].slave_num]) {
                            printf("  电机%d: 当前位置=%d，目标位置已设置为%d（防止电机移动）\n", 
                                   motors[i].slave_num, current_pos, current_pos);
                            if (position_limits[motors[i].slave_num].enabled) {
                                if (position_limits[motors[i].slave_num].initial_position_set) {
                                    int32_t min_abs = position_limits[motors[i].slave_num].initial_position + 
                                                      position_limits[motors[i].slave_num].min_limit;
                                    int32_t max_abs = position_limits[motors[i].slave_num].initial_position + 
                                                      position_limits[motors[i].slave_num].max_limit;
                                    printf("    限位范围: [%d, %d] (绝对位置，初始位置=%d)\n",
                                           min_abs, max_abs, 
                                           position_limits[motors[i].slave_num].initial_position);
                                } else {
                                    printf("    限位范围: [%d, %d] (相对于初始位置，初始位置待记录)\n",
                                           position_limits[motors[i].slave_num].min_limit,
                                           position_limits[motors[i].slave_num].max_limit);
                                }
                            }
                            pos_init_printed[motors[i].slave_num] = 1;
                        }
                    }
                }
                
                /* 持续发送目标位置和模式（确保初始化时设置的位置被持续发送） */
                /* 注意：不要更新target_position，保持初始设置的值 */
                set_target_position_pdo(&motors[i], motors[i].target_position);
                set_motor_mode_pdo(&motors[i], MODE_CSP);
                /* 速度控制已移除：只保留位置控制 */
            }
            
            /* 检查是否所有电机都已使能（需要连续多次都是使能状态才认为稳定） */
            int all_enabled = 1;
            for (int i = 0; i < motor_count; i++) {
                if (motors[i].cia402_state != STATE_OPERATION_ENABLED) {
                    all_enabled = 0;
                    break;
                }
            }
            
            /* 需要连续至少10次有效WKC且所有电机都使能，才认为状态稳定 */
            static int enable_stable_count = 0;
            if (all_enabled) {
                enable_stable_count++;
                if (enable_stable_count >= 10 && valid_wkc_count >= 10) {
                    printf("✓ 所有电机已使能，位置初始化完成（状态已稳定，连续%d次）\n", enable_stable_count);
                    break;
                }
            } else {
                enable_stable_count = 0;  // 重置计数器
            }
        }
        
        enable_attempts++;
        usleep(50000);  // 50ms间隔，更快响应
    }
    
    /* 如果还未全部使能，继续尝试使能（最多再尝试200次，约10秒） */
    if (enable_attempts >= max_enable_attempts) {
        printf("继续尝试使能所有电机...\n");
        int continue_enable_attempts = 0;
        const int max_continue_attempts = 200;  // 再尝试200次（约10秒）
        
        while (continue_enable_attempts < max_continue_attempts) {
            ecx_send_processdata(&ctx);
            wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
            
            if (wkc >= expectedWKC) {
                int all_enabled_now = 1;
                for (int i = 0; i < motor_count; i++) {
                    update_motor_status(&motors[i]);
                    set_motor_mode_pdo(&motors[i], MODE_CSP);
                    enable_motor(&motors[i]);
                    
                    if (motors[i].cia402_state != STATE_OPERATION_ENABLED) {
                        all_enabled_now = 0;
                    }
                }
                
                if (all_enabled_now) {
                    printf("✓ 所有电机已使能！\n");
                    break;
                }
            }
            
            continue_enable_attempts++;
            usleep(50000);  // 50ms间隔
        }
        
        if (continue_enable_attempts >= max_continue_attempts) {
            printf("警告: 达到最大使能尝试次数（共%d次），部分电机可能未使能\n", max_enable_attempts + max_continue_attempts);
        }
    }
    
    /* 参考标准SOEM例程：在进入OPERATIONAL后，立即开始周期性数据交换 */
    /* 持续发送PDO数据，确保电机状态稳定（参考ec_sample.c的标准流程） */
    printf("持续发送PDO数据以稳定电机状态（参考标准SOEM例程）...\n");
    
    /* 参考标准例程：等待网络同步（ec_sample.c中在ecx_configdc后等待1秒） */
    printf("等待网络同步（1秒）...\n");
    for (int sync = 0; sync < 20; sync++) {
        ecx_send_processdata(&ctx);
        ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        usleep(50000);  // 50ms，总共1秒
    }
    printf("✓ 网络同步完成\n");
    
    /* 持续发送PDO数据，确保电机状态稳定 */
    int stable_count = 0;
    const int required_stable_count = 20;  // 需要连续20次都是使能状态（约1秒）
    
    printf("持续发送PDO数据并检查电机状态...\n");
    for (int i = 0; i < 200; i++) {  // 最多发送200次（约10秒），确保状态稳定
        /* 先发送和接收数据，获取最新状态 */
        ecx_send_processdata(&ctx);
        wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        
        if (wkc >= expectedWKC) {
            /* 更新所有电机状态 */
            for (int j = 0; j < motor_count; j++) {
                update_motor_status(&motors[j]);
                
                /* 确保目标位置等于实际位置（防止电机移动） */
                /* 如果目标位置还未设置（为0），或者与实际位置差距较大，更新为目标位置 */
                int32_t current_pos = motors[j].actual_position;
                
                /* 如果初始位置还未记录，记录初始位置（使用上电通信完成后编码器反馈的实际位置） */
                static int initial_pos_recorded_stable[EC_MAXSLAVE] = {0};
                if (!initial_pos_recorded_stable[motors[j].slave_num] && i == 10) {
                    /* 在第10次循环时记录初始位置（此时通信已稳定，编码器反馈可靠） */
                    /* 记录的是实际编码器反馈的位置，不是编码器为零时的位置 */
                    set_motor_initial_position(motors[j].slave_num, current_pos);
                    initial_pos_recorded_stable[motors[j].slave_num] = 1;
                }
                
                if (motors[j].target_position == 0 || abs(current_pos - motors[j].target_position) > 100) {
                    /* 应用限位后再设置目标位置 */
                    int32_t limited_pos = apply_position_limit(motors[j].slave_num, current_pos);
                    motors[j].target_position = limited_pos;
                    int slave_idx = motors[j].slave_num;
                    trajectory[slave_idx].target_position = limited_pos;
                    trajectory[slave_idx].current_position = limited_pos;
                    trajectory[slave_idx].active = 0;
                    last_target_positions[slave_idx] = limited_pos;
                }
            }
            
            /* 检查是否所有电机都已使能 */
            int all_enabled_now = 1;
            for (int j = 0; j < motor_count; j++) {
                if (motors[j].cia402_state != STATE_OPERATION_ENABLED) {
                    all_enabled_now = 0;
                }
            }
            
            if (all_enabled_now) {
                stable_count++;
                if (stable_count >= required_stable_count) {
                    printf("✓ 电机状态已稳定（连续%d次都是使能状态，约%.1f秒）\n", 
                           required_stable_count, required_stable_count * 0.05);
                    break;
                }
            } else {
                stable_count = 0;  // 重置计数器
            }
        }
        
        /* 准备下一次循环：设置模式和参数，驱动状态机，发送目标位置和速度 */
        for (int j = 0; j < motor_count; j++) {
            /* 持续设置模式和参数 */
            set_motor_mode_pdo(&motors[j], MODE_CSP);
            set_max_torque_pdo(&motors[j], motors[j].max_torque);
            /* 持续驱动状态机使能（关键：每个周期都调用） */
            enable_motor(&motors[j]);
            /* 持续发送目标位置（确保目标位置等于实际位置） */
            set_target_position_pdo(&motors[j], motors[j].target_position);
            /* 速度控制已移除：只保留位置控制 */
        }
        
        usleep(50000);  // 50ms间隔（与主循环周期一致）
    }
    
    if (stable_count < required_stable_count) {
        printf("⚠️  警告: 电机状态可能不稳定（稳定次数: %d/%d）\n", stable_count, required_stable_count);
        printf("  提示: 电机将在主循环中继续尝试使能\n");
    }
    
    /* 显示最终状态 */
    ecx_send_processdata(&ctx);
    wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
    if (wkc >= expectedWKC) {
        for (int i = 0; i < motor_count; i++) {
            update_motor_status(&motors[i]);
            const char *enabled_str = (motors[i].cia402_state == STATE_OPERATION_ENABLED) ? "已使能" : "未使能";
            printf("  电机%d: %s (状态字=0x%04X)\n", 
                   motors[i].slave_num, enabled_str, motors[i].status_word);
        }
    }
    
    printf("✓ 初始化完成\n\n");
    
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

