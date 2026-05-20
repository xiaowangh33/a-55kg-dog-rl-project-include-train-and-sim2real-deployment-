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

/* 位置限位配置结构 - 已暂时禁用 */
/*
typedef struct {
    int motor_id;          // 电机ID（从站编号）
    int32_t min_limit;     // 最小位置限制
    int32_t max_limit;     // 最大位置限制
    int enabled;           // 是否启用限位（1=启用，0=禁用）
} position_limit_t;

// 位置限位配置数组
static position_limit_t position_limits[] = {
    {1, 0, 600000, 1},        // 从站1: 0 ~ 600000
    {2, -450000, -70000, 1},  // 从站2: -450000 ~ -70000
    {3, -1200000, 0, 1},      // 从站3: -1200000 ~ 0
    {0, 0, 0, 0}              // 结束标记
};

// 获取指定电机的位置限位配置
static position_limit_t* get_position_limit(int motor_id)
{
    for (int i = 0; position_limits[i].motor_id != 0; i++) {
        if (position_limits[i].motor_id == motor_id && position_limits[i].enabled) {
            return &position_limits[i];
        }
    }
    return NULL;  // 该电机没有限位配置
}
*/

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
    
    /* 边界保护相关变量 */
    int32_t zero_position;        // 零点位置（初始化时读取的位置）
    int32_t boundary_position;    // 边界位置（零点逆时针90度）
    int boundary_initialized;     // 是否已初始化边界（0=未初始化，1=已初始化）
    int in_safe_range;            // 是否在安全范围内（0=超出边界，1=在范围内）
    int16_t saved_torque;         // 保存的力矩命令（用于边界恢复）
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

/* 编码器参数（Biss C：单圈17位+多圈16位） */
#define ENCODER_SINGLE_TURN_BITS 17
#define ENCODER_MULTI_TURN_BITS 16
#define ENCODER_SINGLE_TURN_COUNTS (1UL << ENCODER_SINGLE_TURN_BITS)  // 131072 counts/圈
#define BOUNDARY_ANGLE_DEGREES 90  // 边界角度：90度
#define BOUNDARY_ANGLE_COUNTS ((int32_t)(ENCODER_SINGLE_TURN_COUNTS * BOUNDARY_ANGLE_DEGREES / 360.0))  // 约32768 counts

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
    if (!motor || !motor->inputs) {
        static int null_warning = 0;
        if (null_warning++ < 3) {
            printf("[警告] update_motor_status: motor或inputs为NULL\n");
        }
        return;
    }
    
    /* 读取状态之前，先读取原始字节用于调试 */
    uint16_t old_status = motor->status_word;
    
    motor->status_word = read_u16(motor->inputs, motor->offset_status_word);
    motor->actual_position = read_s32(motor->inputs, motor->offset_actual_pos);
    motor->actual_torque = read_s16(motor->inputs, motor->offset_actual_torque);
    motor->mode_display = read_u8(motor->inputs, motor->offset_mode_disp);
    
    /* 调试：如果状态字发生变化，输出信息 */
    static int status_change_count[EC_MAXSLAVE] = {0};
    if (old_status != motor->status_word && old_status != 0) {
        status_change_count[motor->slave_num]++;
        if (status_change_count[motor->slave_num] <= 3) {
            printf("[状态变化] 电机%d: 状态字从 0x%04X 变为 0x%04X\n",
                   motor->slave_num, old_status, motor->status_word);
        }
    }
    
    /* 调试：如果状态字为0x0000，可能是PDO数据未正确接收 */
    static int zero_status_warn[EC_MAXSLAVE] = {0};
    if (motor->status_word == 0x0000 && zero_status_warn[motor->slave_num] < 5) {
        printf("[调试] 电机%d: 状态字为0x0000，可能是PDO数据未接收。inputs=%p, offset=%d\n",
               motor->slave_num, (void*)motor->inputs, motor->offset_status_word);
        /* 尝试读取原始字节 */
        if (motor->inputs && motor->offset_status_word < 10) {
            uint8_t byte0 = motor->inputs[motor->offset_status_word];
            uint8_t byte1 = motor->inputs[motor->offset_status_word + 1];
            printf("[调试] 电机%d: 原始字节 [%d]=0x%02X, [%d]=0x%02X\n",
                   motor->slave_num, motor->offset_status_word, byte0,
                   motor->offset_status_word + 1, byte1);
        }
        zero_status_warn[motor->slave_num]++;
    }
    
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
     * 注意：状态字0x02D0的bit 6=1，表示SWITCH_ON_DISABLED，需要从该状态开始使能
     */
    /* 首先检查故障状态 */
    if (motor->status_word & 0x0008) {
        /* bit 3 = 1: Fault */
        motor->cia402_state = STATE_FAULT;
        motor->fault = 1;
    } 
    /* 然后检查bit 6 (Switch on disabled) - 优先级最高，必须在检查bit 2之前 */
    /* 注意：0x02D0 = 0b0000 0010 1101 0000，bit 6=1，必须被识别为SWITCH_ON_DISABLED */
    else if ((motor->status_word & 0x0040) != 0) {
        /* bit 6 = 1: Switch on disabled (注意：0x02D0的bit 6=1，表示SWITCH_ON_DISABLED) */
        /* 即使其他位（如bit 4, 5, 10）也是1，只要bit 6=1，就是SWITCH_ON_DISABLED */
        motor->cia402_state = STATE_SWITCH_ON_DISABLED;
        motor->fault = 0;
    } 
    /* 然后检查bit 2 (Operation enabled) - 只有在bit 6=0的情况下才检查 */
    else if ((motor->status_word & 0x0004) != 0) {
        /* bit 2 = 1 且 bit 6 = 0: Operation enabled */
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    }
    /* 最后检查其他状态 */
    else if ((motor->status_word & 0x004F) == 0x0000) {
        /* bit[0:6] = 000 0000: Not ready to switch on 或 Switch on disabled 初始状态 */
        /* 0x0000通常表示Switch on disabled状态，需要从该状态开始使能流程 */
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
        } else {
            /* 默认认为是Switch on disabled */
            motor->cia402_state = STATE_SWITCH_ON_DISABLED;
            motor->fault = 0;
        }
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

/* 检查实际位置是否超出限位范围 - 已暂时禁用 */
/*
static int check_position_limit(int motor_id, int32_t actual_position)
{
    position_limit_t *limit = get_position_limit(motor_id);
    if (!limit) {
        return 0;  // 该电机没有限位配置，返回在范围内
    }
    
    if (actual_position < limit->min_limit) {
        return -1;  // 超出下限
    } else if (actual_position > limit->max_limit) {
        return 1;  // 超出上限
    }
    return 0;  // 在范围内
}
*/

/* 检查并应用力矩限制（根据位置和力矩方向） - 已暂时禁用 */
/*
static int16_t apply_torque_limit(int motor_id, int32_t actual_position, int16_t target_torque)
{
    position_limit_t *limit = get_position_limit(motor_id);
    if (!limit) {
        return target_torque;  // 该电机没有限位配置，直接返回
    }
    
    // 检查位置是否超出边界
    int limit_status = check_position_limit(motor_id, actual_position);
    
    if (limit_status < 0) {
        // 超出下限：只允许正力矩（让电机回到边界内）
        if (target_torque <= 0) {
            static int limit_warn_count[EC_MAXSLAVE] = {0};
            if (limit_warn_count[motor_id]++ % 2000 == 0) {  // 每1秒警告一次
                printf("[位置限位] 电机%d: 实际位置=%d < 最小值%d，只允许正力矩，当前力矩=%d已被限制为0\n",
                       motor_id, actual_position, limit->min_limit, target_torque);
            }
            return 0;
        }
        return target_torque;  // 正力矩允许，让电机回到边界内
    } else if (limit_status > 0) {
        // 超出上限：只允许负力矩（让电机回到边界内）
        if (target_torque >= 0) {
            static int limit_warn_count[EC_MAXSLAVE] = {0};
            if (limit_warn_count[motor_id]++ % 2000 == 0) {  // 每1秒警告一次
                printf("[位置限位] 电机%d: 实际位置=%d > 最大值%d，只允许负力矩，当前力矩=%d已被限制为0\n",
                       motor_id, actual_position, limit->max_limit, target_torque);
            }
            return 0;
        }
        return target_torque;  // 负力矩允许，让电机回到边界内
    }
    
    // 在范围内：检查是否接近边界，如果是则限制力矩方向
    if (actual_position <= limit->min_limit) {
        // 在下限边界：不允许负力矩（会继续向下）
        if (target_torque < 0) {
            static int limit_warn_count[EC_MAXSLAVE] = {0};
            if (limit_warn_count[motor_id]++ % 2000 == 0) {  // 每1秒警告一次
                printf("[位置限位] 电机%d: 位置=%d已达下限%d，负力矩已被限制为0\n",
                       motor_id, actual_position, limit->min_limit);
            }
            return 0;
        }
    } else if (actual_position >= limit->max_limit) {
        // 在上限边界：不允许正力矩（会继续向上）
        if (target_torque > 0) {
            static int limit_warn_count[EC_MAXSLAVE] = {0};
            if (limit_warn_count[motor_id]++ % 2000 == 0) {  // 每1秒警告一次
                printf("[位置限位] 电机%d: 位置=%d已达上限%d，正力矩已被限制为0\n",
                       motor_id, actual_position, limit->max_limit);
            }
            return 0;
        }
    }
    
    // 在范围内且不接近边界：允许所有力矩
    return target_torque;
}
*/

/* 检查位置是否在安全范围内（基于单圈位置） */
static int check_position_in_range(motor_t *motor)
{
    if (!motor || !motor->boundary_initialized) {
        return 1;  // 未初始化边界，允许所有操作
    }
    
    int32_t current_pos = motor->actual_position;
    int32_t zero_pos = motor->zero_position;
    int32_t boundary_pos = motor->boundary_position;
    
    /* 对于多圈绝对式编码器，需要提取单圈位置进行比较 */
    /* 单圈17位 = 131072 counts，对单圈位置取模 */
    int32_t current_single_turn = ((current_pos % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
    int32_t zero_single_turn = ((zero_pos % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
    int32_t boundary_single_turn = ((boundary_pos % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
    
    /* 边界范围：从boundary_single_turn（零点逆时针90度）到zero_single_turn（零点） */
    /* 由于是逆时针，boundary_single_turn应该小于zero_single_turn（如果跨越0度则大于） */
    if (boundary_single_turn < zero_single_turn) {
        /* 正常情况：boundary_single_turn < zero_single_turn，范围是 [boundary_single_turn, zero_single_turn] */
        if (current_single_turn >= boundary_single_turn && current_single_turn <= zero_single_turn) {
            return 1;  // 在范围内
        }
    } else if (boundary_single_turn > zero_single_turn) {
        /* 处理跨越0度的情况：如果boundary_single_turn > zero_single_turn，说明跨越了0度 */
        /* 范围应该是 [boundary_single_turn, 131072) 或 [0, zero_single_turn] */
        if (current_single_turn >= boundary_single_turn || current_single_turn <= zero_single_turn) {
            return 1;  // 在范围内（跨越0度的情况）
        }
    } else {
        /* boundary_single_turn == zero_single_turn，这种情况不应该发生，但为了安全，允许所有位置 */
        return 1;
    }
    
    return 0;  // 超出范围
}

/* 通过PDO设置目标力矩（使用0x1605 RxPdo中的Target Torque），带边界保护 */
static void set_target_torque_pdo(motor_t *motor, int16_t torque)
{
    if (!motor || !motor->outputs) return;
    
    /* 检查边界保护 */
    int in_range = check_position_in_range(motor);
    
    if (!in_range) {
        /* 超出边界：判断力矩方向，只有使位置更远离安全范围的力矩才置零 */
        int should_zero_torque = 0;  // 是否需要置零
        
        if (motor->boundary_initialized) {
            /* 提取单圈位置 */
            int32_t current_single_turn = ((motor->actual_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
            int32_t zero_single_turn = ((motor->zero_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
            int32_t boundary_single_turn = ((motor->boundary_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
            
            /* 判断当前位置相对于安全范围的位置 */
            if (boundary_single_turn < zero_single_turn) {
                /* 正常情况：安全范围是 [boundary_single_turn, zero_single_turn] */
                if (current_single_turn > zero_single_turn) {
                    /* 位置在零点之后（逆时针方向超出）：正力矩会使其更远，负力矩会使其回来 */
                    if (torque > 0) {
                        should_zero_torque = 1;  // 正力矩使其更远，需要置零
                    }
                } else if (current_single_turn < boundary_single_turn) {
                    /* 位置在边界之前（顺时针方向超出）：负力矩会使其更远，正力矩会使其回来 */
                    if (torque < 0) {
                        should_zero_torque = 1;  // 负力矩使其更远，需要置零
                    }
                }
            } else if (boundary_single_turn > zero_single_turn) {
                /* 跨越0度的情况：安全范围是 [boundary_single_turn, 131072) 或 [0, zero_single_turn] */
                /* 超出安全范围的位置在 (zero_single_turn, boundary_single_turn) 之间 */
                if (current_single_turn > zero_single_turn && current_single_turn < boundary_single_turn) {
                    /* 位置在两个边界之间（超出安全范围） */
                    /* 需要判断是顺时针还是逆时针方向超出 */
                    /* 计算到零点和边界的距离（考虑编码器的循环特性） */
                    int32_t dist_to_zero = current_single_turn - zero_single_turn;  // 直接距离（逆时针方向）
                    int32_t dist_to_boundary = boundary_single_turn - current_single_turn;  // 直接距离（逆时针方向）
                    
                    if (dist_to_zero < dist_to_boundary) {
                        /* 更接近零点，逆时针方向超出：正力矩使其更远，负力矩使其回来 */
                        if (torque > 0) {
                            should_zero_torque = 1;  // 正力矩使其更远，需要置零
                        }
                        // 负力矩使其回来，允许
                    } else {
                        /* 更接近边界，顺时针方向超出：负力矩使其更远，正力矩使其回来 */
                        if (torque < 0) {
                            should_zero_torque = 1;  // 负力矩使其更远，需要置零
                        }
                        // 正力矩使其回来，允许
                    }
                } else {
                    /* 位置不在 (zero_single_turn, boundary_single_turn) 之间，但在安全范围外 */
                    /* 这种情况不应该发生（因为check_position_in_range应该已经处理了） */
                    /* 但为了安全，允许力矩（可能是边界检查逻辑有问题） */
                    /* 实际上，如果位置 >= boundary_single_turn 或 <= zero_single_turn，应该在安全范围内 */
                    /* 如果到这里，说明check_position_in_range的判断有问题，但为了安全，允许力矩 */
                }
            }
        } else {
            /* 未初始化边界，默认置零 */
            should_zero_torque = 1;
        }
        
        if (should_zero_torque) {
            /* 力矩方向会使位置更远离安全范围，需要置零 */
            if (motor->in_safe_range) {
                /* 刚刚超出边界，打印警告 */
                static int boundary_warn_count[EC_MAXSLAVE] = {0};
                if (boundary_warn_count[motor->slave_num]++ % 2000 == 0) {  // 每1秒警告一次
                    int32_t zero_single = ((motor->zero_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                    int32_t boundary_single = ((motor->boundary_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                    int32_t current_single = ((motor->actual_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                    printf("[边界保护] 电机%d: 位置=%d (单圈:%d) 超出安全范围 [单圈:%d, %d]，力矩方向使其更远，已自动置零\n",
                           motor->slave_num, motor->actual_position, current_single,
                           boundary_single, zero_single);
                }
            }
            motor->in_safe_range = 0;
            torque = 0;  // 强制力矩为0
            /* 保存原始力矩命令，等待回到范围内时恢复 */
            motor->saved_torque = motor->target_torque;
        } else {
            /* 力矩方向会使位置回到安全范围，允许力矩 */
            if (motor->in_safe_range) {
                /* 刚刚超出边界，但力矩方向正确，打印信息 */
                static int boundary_recover_torque_count[EC_MAXSLAVE] = {0};
                if (boundary_recover_torque_count[motor->slave_num]++ % 2000 == 0) {  // 每1秒打印一次
                    int32_t zero_single = ((motor->zero_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                    int32_t boundary_single = ((motor->boundary_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                    int32_t current_single = ((motor->actual_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                    printf("[边界保护] 电机%d: 位置=%d (单圈:%d) 超出安全范围，但力矩方向朝向安全范围，允许力矩\n",
                           motor->slave_num, motor->actual_position, current_single);
                }
            }
            motor->in_safe_range = 0;  // 仍在边界外
        }
    } else {
        /* 在范围内：允许力矩命令 */
        if (!motor->in_safe_range) {
            /* 刚刚回到范围内，恢复保存的力矩命令 */
            /* 限制消息打印频率，避免频繁输出（每2000次调用约1秒打印一次） */
            static int boundary_recover_count[EC_MAXSLAVE] = {0};
            boundary_recover_count[motor->slave_num]++;
            if (boundary_recover_count[motor->slave_num] % 2000 == 0) {  // 每1秒打印一次
                int32_t zero_single = ((motor->zero_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                int32_t boundary_single = ((motor->boundary_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                int32_t current_single = ((motor->actual_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                printf("[边界保护] 电机%d: 位置=%d (单圈:%d) 已回到安全范围 [单圈:%d, %d]，恢复力矩命令\n",
                       motor->slave_num, motor->actual_position, current_single,
                       boundary_single, zero_single);
            }
            /* 如果用户设置了新的力矩，使用新力矩；否则恢复保存的力矩 */
            if (torque == 0 && motor->saved_torque != 0) {
                torque = motor->saved_torque;
            }
        }
        motor->in_safe_range = 1;
    }
    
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
    
    /* 注意：不需要在这里调用update_motor_status，因为调用者应该已经更新了状态 */
    
    switch (motor->cia402_state) {
        case STATE_FAULT:
            /* 故障复位：需要先清除bit 7，然后设置bit 7上升沿来复位故障 */
            /* 根据CiA-402标准，故障复位序列：先清除bit 7，再设置bit 7 */
            {
                static int fault_reset_state[EC_MAXSLAVE] = {0};
                fault_reset_state[motor->slave_num]++;
                
                if (fault_reset_state[motor->slave_num] % 2 == 1) {
                    /* 第一步：清除bit 7（发送正常使能控制字，bit 7=0） */
                    write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
                } else {
                    /* 第二步：设置bit 7（发送故障复位控制字，bit 7=1） */
                    write_u16(motor->outputs, motor->offset_control_word, CW_FAULT_RESET);
                }
            }
            break;
        case STATE_SWITCH_ON_DISABLED:
            /* 从SWITCH_ON_DISABLED到READY_TO_SWITCH_ON：需要发送SHUTDOWN (0x0006) */
            /* 根据CiA-402标准，需要状态字bit 4=1 (Voltage enabled) 和 bit 5=1 (Quick stop) */
            /* 状态字0x02D0 = bit 4(Voltage)=1, bit 5(Quick stop)=1, bit 6(Switch on disabled)=1 */
            /* 参考ec_sample_sea_three.c的实现，使用控制字序列来确保正确转换 */
            {
                static int sequence_cycle[EC_MAXSLAVE] = {0};
                static int debug_print_count[EC_MAXSLAVE] = {0};
                sequence_cycle[motor->slave_num]++;
                
                /* 尝试先发送Quick stop，然后发送SHUTDOWN */
                if (sequence_cycle[motor->slave_num] % 3 == 1) {
                    /* 第一步：发送 Quick stop (0x0002) 来确保 bit 5 激活 */
                    write_u16(motor->outputs, motor->offset_control_word, CW_QUICK_STOP);
                    if (debug_print_count[motor->slave_num] < 3) {
                        printf("[调试] 电机%d: SW_DIS(0x%04X) -> 发送Quick Stop (0x%04X)\n",
                               motor->slave_num, motor->status_word, CW_QUICK_STOP);
                        debug_print_count[motor->slave_num]++;
                    }
                } else {
                    /* 其他周期：发送 SHUTDOWN (0x0006) */
                    write_u16(motor->outputs, motor->offset_control_word, CW_SHUTDOWN);
                    if (debug_print_count[motor->slave_num] >= 3 && debug_print_count[motor->slave_num] < 6) {
                        printf("[调试] 电机%d: SW_DIS(0x%04X) -> 发送SHUTDOWN (0x%04X)\n",
                               motor->slave_num, motor->status_word, CW_SHUTDOWN);
                        debug_print_count[motor->slave_num]++;
                    }
                }
            }
            break;
        case STATE_READY_TO_SWITCH_ON:
            write_u16(motor->outputs, motor->offset_control_word, CW_SWITCH_ON);
            break;
        case STATE_SWITCHED_ON:
            /* 从SWITCHED_ON到OPERATION_ENABLED：发送CW_ENABLE_OPERATION (0x000F) */
            write_u16(motor->outputs, motor->offset_control_word, CW_ENABLE_OPERATION);
            break;
        case STATE_OPERATION_ENABLED:
            /* Profile Torque模式：保持ENABLE_OPERATION控制字 */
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
    
    /* 重新扫描从站配置以更新PDO大小（必须在PDO配置后调用） */
    ecx_config_init(&ctx);
    
    /* ecx_config_init可能会重置从站状态，需要重新读取状态 */
    ecx_readstate(&ctx);
    
    /* 关键：在ecx_config_map_group之前，需要将所有从站切换到PRE_OP状态 */
    /* ecx_config_map_group内部会尝试将从站从PRE_OP切换到SAFE_OP */
    /* 如果从站已经在SAFE_OP，可能导致状态混乱 */
    printf("  将所有从站切换到PRE_OP状态（准备进行PDO映射）...\n");
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        ctx.slavelist[i].state = EC_STATE_PRE_OP;
        ecx_writestate(&ctx, i);
    }
    ecx_statecheck(&ctx, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE * 2);
    ecx_readstate(&ctx);
    usleep(100000);
    
    /* 关键：在ecx_config_map_group之前，先清零IOmap并初始化输出数据 */
    /* 这确保从站在进入SAFE_OP时接收到的是有效的输出数据 */
    memset(IOmap, 0, sizeof(IOmap));
    
    /* 在映射之前，先初始化IOmap的输出部分（如果可能的话） */
    /* 注意：此时从站的outputs指针可能还没有设置，所以先映射再初始化 */
    
    group = &ctx.grouplist[0];
    ecx_config_map_group(&ctx, IOmap, 0);
    expectedWKC = (group->outputsWKC * 2) + group->inputsWKC;
    printf("✓ PDO映射完成\n");
    printf("  输出: %d 字节, 输入: %d 字节\n", group->Obytes, group->Ibytes);
    printf("  outputsWKC: %d, inputsWKC: %d\n", group->outputsWKC, group->inputsWKC);
    printf("  期望 WKC: %d (计算公式: outputsWKC*2 + inputsWKC = %d*2 + %d)\n\n", 
           expectedWKC, group->outputsWKC, group->inputsWKC);
    
    /* 关键：在ecx_config_map_group之后立即初始化输出PDO缓冲区 */
    /* ecx_config_map_group会将从站切换到SAFE_OP，从站会立即检查输出PDO数据 */
    /* 必须在从站进入SAFE_OP之前或之后立即初始化输出缓冲区，确保数据有效 */
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        if (ctx.slavelist[i].outputs) {
            /* 清零整个输出缓冲区 */
            memset(ctx.slavelist[i].outputs, 0, ctx.slavelist[i].Obytes);
            
            /* RxPdo 0x1605 结构（16字节）：
             * offset 0:  Target Position (4 bytes) - 初始化为0
             * offset 4:  Target Velocity (4 bytes) - 初始化为0
             * offset 8:  Target Torque (2 bytes) - 初始化为0
             * offset 10: Max Torque (2 bytes)
             * offset 12: Control word (2 bytes)
             * offset 14: Mode of operation (1 byte)
             * offset 15: Padding (1 byte)
             */
            
            /* 初始化目标位置为0（32位整数，小端序） */
            int32_t *target_pos = (int32_t*)(ctx.slavelist[i].outputs + 0);
            *target_pos = 0;
            
            /* 初始化目标速度为0（32位整数，小端序） */
            int32_t *target_vel = (int32_t*)(ctx.slavelist[i].outputs + 4);
            *target_vel = 0;
            
            /* 初始化目标力矩为0（16位整数，小端序） */
            int16_t *target_torque = (int16_t*)(ctx.slavelist[i].outputs + 8);
            *target_torque = 0;
            
            /* 初始化最大力矩限制 */
            uint16_t *max_torque = (uint16_t*)(ctx.slavelist[i].outputs + 10);
            *max_torque = MAX_TORQUE;
            
            /* 初始化控制字为SHUTDOWN（安全状态） */
            uint16_t *control_word = (uint16_t*)(ctx.slavelist[i].outputs + 12);
            *control_word = CW_SHUTDOWN;
            
            /* 初始化模式为Profile Torque */
            uint8_t *mode = (uint8_t*)(ctx.slavelist[i].outputs + 14);
            *mode = MODE_PROFILE_TORQUE;
        }
    }
    
    /* 关键：ecx_config_map_group会将从站从PRE_OP切换到SAFE_OP */
    /* 此时需要立即发送正确的输出PDO数据，确保从站接收到有效数据 */
    ecx_readstate(&ctx);
    printf("  映射后检查从站状态...\n");
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        printf("    从站 %d 状态: 0x%02X, 错误码: 0x%04X\n", 
               i, ctx.slavelist[i].state, ctx.slavelist[i].ALstatuscode);
    }
    
    /* 立即发送多次PDO数据，让从站能够接收到有效的输出数据并验证 */
    printf("  发送初始PDO数据以验证输出配置...\n");
    for (int i = 0; i < 20; i++) {
        ecx_send_processdata(&ctx);
        int wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        
        /* 每5次检查一次状态 */
        if (i % 5 == 4) {
            ecx_readstate(&ctx);
            int all_ok = 1;
            for (int j = 1; j <= ctx.slavecount && j <= MAX_SLAVES; j++) {
                if (ctx.slavelist[j].ALstatuscode != 0x0000) {
                    all_ok = 0;
                }
            }
            if (all_ok && wkc >= expectedWKC) {
                printf("    ✓ 所有从站输出PDO数据验证通过 (WKC=%d)\n", wkc);
                break;
            }
        }
        usleep(10000);
    }
    
    /* 最终检查状态 */
    ecx_readstate(&ctx);
    int has_error = 0;
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        if (ctx.slavelist[i].ALstatuscode != 0x0000) {
            printf("    ⚠️  从站 %d 错误码: 0x%04X : %s\n",
                   i, ctx.slavelist[i].ALstatuscode,
                   ec_ALstatuscode2string(ctx.slavelist[i].ALstatuscode));
            has_error = 1;
        }
    }
    if (!has_error) {
        printf("    ✓ 所有从站输出PDO数据验证通过\n");
    }
    printf("\n");
    
    printf("Step 4: 配置分布式时钟...\n");
    ecx_configdc(&ctx);
    printf("✓ 分布式时钟配置完成\n\n");
    
    /* 让网络同步时钟（参考ec_sample.c） */
    printf("等待网络同步时钟（1秒）...\n");
    usleep(1000000);  // 1秒，让网络同步时钟
    printf("✓ 网络同步完成\n\n");
    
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
        
        /* 初始化边界保护变量 */
        motors[motor_count].zero_position = 0;
        motors[motor_count].boundary_position = 0;
        motors[motor_count].boundary_initialized = 0;
        motors[motor_count].in_safe_range = 1;  // 默认在范围内
        motors[motor_count].saved_torque = 0;
        
        /* 初始化目标位置为0（将在进入OPERATIONAL后设置为当前位置） */
        write_s32(motors[motor_count].outputs, motors[motor_count].offset_target_pos, 0);
        
        printf("从站 %d: 输入=%d字节, 输出=%d字节\n", i, 
               motors[motor_count].input_size, motors[motor_count].output_size);
        
        motor_count++;
    }
    
    printf("✓ 共初始化 %d 个电机\n\n", motor_count);
}

/* 切换到OPERATIONAL状态（参考ec_sample.c的实现） */
static int switch_to_operational_state(void)
{
    printf("Step 6: 切换到OPERATIONAL状态...\n");
    
    /* 首先确保所有从站在SAFE_OP状态 */
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        ctx.slavelist[i].state = EC_STATE_SAFE_OP;
        ecx_writestate(&ctx, i);
    }
    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
    ecx_readstate(&ctx);
    usleep(100000);
    printf("✓ 已进入 SAFE_OP 状态\n\n");
    
    /* 关键：在切换到OPERATIONAL之前，确保所有输出PDO字段都正确设置 */
    /* 然后在SAFE_OP状态下发送几次PDO数据，让从站"热身"并验证输出数据格式 */
    printf("Step 7: 初始化输出PDO数据并预热通信...\n");
    
    /* 确保所有电机的输出字段都正确初始化（在init_motors之后重新确认） */
    for (int i = 0; i < motor_count; i++) {
        if (motors[i].outputs) {
            /* 使用正确的函数设置所有输出字段 */
            set_motor_mode_pdo(&motors[i], MODE_PROFILE_TORQUE);
            set_max_torque_pdo(&motors[i], MAX_TORQUE);
            set_target_torque_pdo(&motors[i], 0);  // 初始力矩为0
            
            /* 设置目标位置和速度为0 */
            write_s32(motors[i].outputs, motors[i].offset_target_pos, 0);
            write_s32(motors[i].outputs, motors[i].offset_target_vel, 0);
            
            /* 设置控制字为SHUTDOWN（安全状态） */
            write_u16(motors[i].outputs, motors[i].offset_control_word, CW_SHUTDOWN);
        }
    }
    
    /* 在SAFE_OP状态下发送多次PDO数据，确保所有从站都接收到有效数据 */
    /* 注意：在SAFE_OP状态下，输出PDO数据会被验证，但不会被应用 */
    /* 参考ec_sample.c：在切换状态前让网络同步1秒，持续发送PDO数据 */
    printf("等待网络同步并预热PDO通信（持续发送PDO数据）...\n");
    int valid_wkc_count = 0;
    int consecutive_valid = 0;
    for (int i = 0; i < 100; i++) {  // 发送100次（约1秒），确保所有从站都收到
        ecx_send_processdata(&ctx);
        int recv_wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        
        /* 检查WKC，如果WKC满足期望值，说明数据被正确接收 */
        if (recv_wkc >= expectedWKC) {
            valid_wkc_count++;
            consecutive_valid++;
        } else {
            consecutive_valid = 0;
        }
        
        /* 每100ms检查一次从站状态，确保没有错误 */
        if (i % 10 == 9) {
            ecx_readstate(&ctx);
            int all_ok = 1;
            for (int j = 1; j <= ctx.slavecount && j <= MAX_SLAVES; j++) {
                if (ctx.slavelist[j].ALstatuscode != 0x0000) {
                    printf("  警告: 从站 %d 在SAFE_OP状态下有错误状态码: 0x%04X\n", 
                           j, ctx.slavelist[j].ALstatuscode);
                    all_ok = 0;
                }
            }
            if (all_ok && consecutive_valid >= 10) {
                printf("  所有从站状态正常，连续有效WKC: %d\n", consecutive_valid);
            }
        }
        
        usleep(10000);  // 10ms间隔（总共约1秒）
    }
    printf("✓ PDO预热完成（已发送100个周期，有效WKC次数: %d/100）\n\n", valid_wkc_count);
    
    /* 最终检查所有从站状态，确保都在SAFE_OP且没有错误 */
    ecx_readstate(&ctx);
    int all_safe_op = 1;
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        if (ctx.slavelist[i].state != EC_STATE_SAFE_OP) {
            printf("  警告: 从站 %d 状态不是SAFE_OP: 0x%02X\n", i, ctx.slavelist[i].state);
            all_safe_op = 0;
        }
        if (ctx.slavelist[i].ALstatuscode != 0x0000) {
            printf("  警告: 从站 %d 有错误状态码: 0x%04X : %s\n", 
                   i, ctx.slavelist[i].ALstatuscode,
                   ec_ALstatuscode2string(ctx.slavelist[i].ALstatuscode));
            all_safe_op = 0;
        }
    }
    if (!all_safe_op) {
        printf("⚠️  部分从站在SAFE_OP状态下有异常，但将继续尝试切换到OPERATIONAL...\n\n");
    }
    
    /* 然后切换到OPERATIONAL状态（参考ec_sample_sea_three.c） */
    printf("Step 8: 切换到 OPERATIONAL 状态...\n");
    ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(&ctx, 0);
    
    /* 等待状态转换，持续发送PDO数据 */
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
        printf("错误: 主站未能进入 OPERATIONAL 状态\n");
        ecx_readstate(&ctx);
        return -1;
    }
    
    /* 主站已进入OPERATIONAL，等待并检查从站状态，并实现重试机制 */
    printf("  检查从站状态并尝试恢复...\n");
    const int MAX_RETRY_ATTEMPTS = 5;  // 最大重试次数
    int retry_count = 0;
    int all_operational = 0;
    
    while (retry_count < MAX_RETRY_ATTEMPTS && !all_operational) {
        ecx_readstate(&ctx);
        all_operational = 1;
        
        /* 检查所有从站状态 */
        for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
            ec_slavet *slave = &ctx.slavelist[i];
            
            if (slave->state != EC_STATE_OPERATIONAL) {
                all_operational = 0;
                
                /* 根据从站状态采用不同的恢复策略 */
                if (slave->state == (EC_STATE_SAFE_OP | EC_STATE_ERROR)) {
                    /* SAFE_OP + ERROR: 先发送ACK清除错误标志 */
                    printf("  [重试 %d/%d] 从站 %d 处于 SAFE_OP+ERROR (0x%02X)，尝试ACK...\n",
                           retry_count + 1, MAX_RETRY_ATTEMPTS, i, slave->state);
                    slave->state = EC_STATE_SAFE_OP | EC_STATE_ACK;
                    ecx_writestate(&ctx, i);
                    usleep(100000);  // 等待100ms
                }
                else if (slave->state == EC_STATE_SAFE_OP) {
                    /* SAFE_OP: 直接切换到OPERATIONAL */
                    printf("  [重试 %d/%d] 从站 %d 处于 SAFE_OP (0x%02X)，切换到OPERATIONAL...\n",
                           retry_count + 1, MAX_RETRY_ATTEMPTS, i, slave->state);
                    slave->state = EC_STATE_OPERATIONAL;
                    ecx_writestate(&ctx, i);
                }
                else if (slave->state > EC_STATE_NONE) {
                    /* 其他错误状态: 尝试重新配置从站 */
                    printf("  [重试 %d/%d] 从站 %d 处于异常状态 (0x%02X, 错误码: 0x%04X: %s)，尝试重新配置...\n",
                           retry_count + 1, MAX_RETRY_ATTEMPTS, i, slave->state, 
                           slave->ALstatuscode, ec_ALstatuscode2string(slave->ALstatuscode));
                    
                    if (ecx_reconfig_slave(&ctx, i, EC_TIMEOUTRET) >= EC_STATE_PRE_OP) {
                        printf("    ✓ 从站 %d 重新配置成功，切换到OPERATIONAL...\n", i);
                        slave->state = EC_STATE_OPERATIONAL;
                        ecx_writestate(&ctx, i);
                    } else {
                        printf("    ✗ 从站 %d 重新配置失败\n", i);
                    }
                }
                else {
                    /* 从站状态为NONE或更差: 检查是否丢失 */
                    printf("  [重试 %d/%d] 从站 %d 状态异常 (0x%02X)，检查连接...\n",
                           retry_count + 1, MAX_RETRY_ATTEMPTS, i, slave->state);
                    ecx_statecheck(&ctx, i, EC_STATE_OPERATIONAL, EC_TIMEOUTRET);
                    
                    if (slave->state == EC_STATE_NONE) {
                        printf("    ✗ 从站 %d 可能已丢失\n", i);
                        if (slave->Ibytes) {
                            memset(slave->inputs, 0x00, slave->Ibytes);
                        }
                    }
                }
            }
        }
        
        if (!all_operational) {
            /* 发送PDO数据，让从站有机会响应状态变化 */
            for (int j = 0; j < 10; j++) {
                ecx_send_processdata(&ctx);
                ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
                usleep(10000);  // 10ms间隔
            }
            
            retry_count++;
            if (retry_count < MAX_RETRY_ATTEMPTS) {
                printf("  等待从站状态恢复（重试 %d/%d）...\n", retry_count, MAX_RETRY_ATTEMPTS);
                usleep(200000);  // 等待200ms
            }
        }
    }
    
    /* 最终检查状态 */
    ecx_readstate(&ctx);
    all_operational = 1;
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        if (ctx.slavelist[i].state != EC_STATE_OPERATIONAL) {
            all_operational = 0;
        }
    }
    
    if (all_operational) {
        printf("✓ 所有从站已成功进入 OPERATIONAL 状态\n\n");
    } else {
        printf("⚠️  部分从站未能进入 OPERATIONAL 状态（已重试 %d 次）\n", MAX_RETRY_ATTEMPTS);
        for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
            if (ctx.slavelist[i].state != EC_STATE_OPERATIONAL) {
                printf("  从站 %d 状态: 0x%02X 状态码: 0x%04X : %s\n",
                       i, ctx.slavelist[i].state, ctx.slavelist[i].ALstatuscode,
                       ec_ALstatuscode2string(ctx.slavelist[i].ALstatuscode));
            }
        }
        printf("  将继续运行，但可能影响通信质量\n\n");
        /* 不再返回-1，允许程序继续运行，但在运行时监控状态 */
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
    /* 显示所有电机的位置限位范围 - 已暂时禁用 */
    /*
    int has_limit = 0;
    for (int i = 0; position_limits[i].motor_id != 0; i++) {
        if (position_limits[i].enabled) {
            if (!has_limit) {
                printf("                               位置限位配置:\n");
                has_limit = 1;
            }
            printf("                               电机%d: %d ~ %d\n",
                   position_limits[i].motor_id,
                   position_limits[i].min_limit,
                   position_limits[i].max_limit);
        }
    }
    if (has_limit) {
        printf("                               接近或超出边界时，力矩会被自动限制为0\n");
    }
    */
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
        if (motors[i].boundary_initialized) {
            int32_t zero_single = ((motors[i].zero_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
            int32_t boundary_single = ((motors[i].boundary_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
            int32_t current_single = ((motors[i].actual_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
            
            printf("  边界保护: 已初始化\n");
            printf("    零点位置: %d (单圈: %d)\n", motors[i].zero_position, zero_single);
            printf("    边界位置: %d (单圈: %d)\n", motors[i].boundary_position, boundary_single);
            printf("    当前位置: %d (单圈: %d)\n", motors[i].actual_position, current_single);
            printf("    安全范围（单圈）: [%d, %d]\n", boundary_single, zero_single);
            printf("    当前位置状态: %s\n", motors[i].in_safe_range ? "在范围内" : "超出边界");
        } else {
            printf("  边界保护: 未初始化\n");
        }
        printf("  状态字: 0x%04X\n", motors[i].status_word);
        printf("  模式显示值: %d", motors[i].mode_display);
        if (motors[i].mode_display == MODE_PROFILE_TORQUE) {
            printf(" (Profile Torque) ✓\n");
        } else {
            printf(" (期望=4) ✗\n");
        }
        printf("  CiA-402状态: %d", motors[i].cia402_state);
        switch (motors[i].cia402_state) {
            case STATE_OPERATION_ENABLED:
                printf(" (已使能) ✓");
                break;
            case STATE_SWITCH_ON_DISABLED:
                printf(" (SWITCH_ON_DISABLED) ✗");
                break;
            case STATE_READY_TO_SWITCH_ON:
                printf(" (READY_TO_SWITCH_ON)");
                break;
            case STATE_SWITCHED_ON:
                printf(" (SWITCHED_ON)");
                break;
            case STATE_FAULT:
                printf(" (故障) ✗");
                break;
            default:
                printf(" (状态%d)", motors[i].cia402_state);
                break;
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
                    /* 应用位置限位 - 已暂时禁用 */
                    /*
                    int32_t current_pos = motors[idx].actual_position;
                    position_limit_t *limit = get_position_limit(motor_id);
                    if (limit) {
                        int limit_status = check_position_limit(motor_id, current_pos);
                        if (limit_status < 0) {
                            // 超出下限：只允许正力矩
                            if (torque <= 0) {
                                printf("[位置限位] 电机%d: 当前位置=%d < 最小值%d，只允许正力矩，力矩已被限制为0\n",
                                       motor_id, current_pos, limit->min_limit);
                                torque = 0;
                            } else {
                                printf("[位置限位] 电机%d: 当前位置=%d < 最小值%d，允许正力矩让电机回到边界内\n",
                                       motor_id, current_pos, limit->min_limit);
                            }
                        } else if (limit_status > 0) {
                            // 超出上限：只允许负力矩
                            if (torque >= 0) {
                                printf("[位置限位] 电机%d: 当前位置=%d > 最大值%d，只允许负力矩，力矩已被限制为0\n",
                                       motor_id, current_pos, limit->max_limit);
                                torque = 0;
                            } else {
                                printf("[位置限位] 电机%d: 当前位置=%d > 最大值%d，允许负力矩让电机回到边界内\n",
                                       motor_id, current_pos, limit->max_limit);
                            }
                        } else {
                            // 在范围内：检查是否接近边界
                            if (current_pos <= limit->min_limit && torque < 0) {
                                printf("[位置限位] 电机%d: 位置=%d已达下限%d，负力矩已被限制为0\n",
                                       motor_id, current_pos, limit->min_limit);
                                torque = 0;
                            } else if (current_pos >= limit->max_limit && torque > 0) {
                                printf("[位置限位] 电机%d: 位置=%d已达上限%d，正力矩已被限制为0\n",
                                       motor_id, current_pos, limit->max_limit);
                                torque = 0;
                            }
                        }
                    }
                    */
                    
                    /* 边界保护：如果位置超出范围，力矩命令会被set_target_torque_pdo自动置零 */
                    /* 这里只保存用户命令，实际应用会在控制循环中通过set_target_torque_pdo进行 */
                    motors[idx].target_torque = torque;
                    printf("✓ 设置电机 %d 目标力矩: %d", motor_id, torque);
                    if (motors[idx].boundary_initialized) {
                        int in_range = check_position_in_range(&motors[idx]);
                        if (!in_range) {
                            /* 判断力矩方向，如果会使位置更远离安全范围，则会被置零 */
                            int32_t current_single = ((motors[idx].actual_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                            int32_t zero_single = ((motors[idx].zero_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                            int32_t boundary_single = ((motors[idx].boundary_position % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                            
                            int will_be_zeroed = 0;
                            if (boundary_single < zero_single) {
                                /* 正常情况 */
                                if (current_single > zero_single && torque > 0) {
                                    will_be_zeroed = 1;
                                } else if (current_single < boundary_single && torque < 0) {
                                    will_be_zeroed = 1;
                                }
                            } else if (boundary_single > zero_single) {
                                /* 跨越0度的情况 */
                                if (current_single > zero_single && current_single < boundary_single) {
                                    int32_t dist_to_zero = current_single - zero_single;
                                    int32_t dist_to_boundary = boundary_single - current_single;
                                    if (dist_to_zero < dist_to_boundary) {
                                        /* 更接近零点，逆时针方向超出 */
                                        if (torque > 0) {
                                            will_be_zeroed = 1;
                                        }
                                    } else {
                                        /* 更接近边界，顺时针方向超出 */
                                        if (torque < 0) {
                                            will_be_zeroed = 1;
                                        }
                                    }
                                }
                            }
                            
                            if (will_be_zeroed) {
                                printf(" (注意：当前位置超出边界，力矩方向使其更远，将被自动置零)");
                            } else {
                                printf(" (注意：当前位置超出边界，但力矩方向朝向安全范围，允许力矩)");
                            }
                        }
                    }
                    printf("\n");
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
                    /* 应用位置限位 - 已暂时禁用 */
                    /*
                    int motor_id = motors[i].slave_num;
                    int32_t current_pos = motors[i].actual_position;
                    int16_t limited_torque = apply_torque_limit(motor_id, current_pos, torque);
                    
                    if (limited_torque != torque && get_position_limit(motor_id) != NULL) {
                        printf("[位置限位] 电机%d: 力矩 %d 已被限制为 %d\n", motor_id, torque, limited_torque);
                    }
                    
                    motors[i].target_torque = limited_torque;
                    */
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
        
        /* 检查从站状态 */
        ecx_readstate(&ctx);
        int all_operational = 1;
        for (int i = 1; i <= ctx.slavecount; i++) {
            if (ctx.slavelist[i].state != EC_STATE_OPERATIONAL) {
                all_operational = 0;
                static int state_warn_count = 0;
                if (state_warn_count++ % 5000 == 0) {
                    printf("[警告] 从站 %d 状态: 0x%02X (期望: 0x08=OPERATIONAL)\n", 
                           i, ctx.slavelist[i].state);
                }
                break;
            }
        }
        
        /* 只有在WKC满足时才处理电机（参考ec_sample_sea_three.c） */
        if (wkc >= expectedWKC) {
            /* 处理所有电机 */
            for (int i = 0; i < motor_count; i++) {
                
                /* 首先更新电机状态（必须在边界初始化之前） */
                update_motor_status(&motors[i]);
                
                /* 持续设置模式和参数（确保模式正确） */
                /* 在所有状态下都尝试设置模式，确保PDO数据持续更新 */
                set_motor_mode_pdo(&motors[i], MODE_PROFILE_TORQUE);
                set_max_torque_pdo(&motors[i], MAX_TORQUE);
                
                /* 通过SDO设置Max Motor Speed（Profile Torque模式需要速度限制，只设置一次） */
                static int speed_set[EC_MAXSLAVE] = {0};
                if (!speed_set[motors[i].slave_num]) {
                    set_max_motor_speed_sdo(motors[i].slave_num, MAX_MOTOR_SPEED);
                    speed_set[motors[i].slave_num] = 1;
                }
                
                /* 如果边界未初始化，在主循环中初始化（确保即使使能流程中未初始化也能初始化） */
                if (!motors[i].boundary_initialized && motors[i].cia402_state == STATE_OPERATION_ENABLED) {
                    int32_t current_pos = motors[i].actual_position;
                    /* 初始化边界保护：记录零点位置 */
                    motors[i].zero_position = current_pos;
                    /* 计算边界位置：零点逆时针旋转90度 */
                    /* 对于多圈绝对式编码器，需要基于单圈位置计算 */
                    int32_t zero_single_turn = ((current_pos % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                    int32_t boundary_single_turn = (zero_single_turn - BOUNDARY_ANGLE_COUNTS + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                    
                    /* 计算绝对边界位置：保持多圈部分不变，只改变单圈部分 */
                    int32_t multi_turn = current_pos - zero_single_turn;
                    motors[i].boundary_position = multi_turn + boundary_single_turn;
                    
                    motors[i].boundary_initialized = 1;
                    motors[i].in_safe_range = 1;
                    motors[i].saved_torque = 0;
                    
                    printf("[边界保护] 电机%d: 边界保护已初始化\n", motors[i].slave_num);
                    printf("    零点位置: %d (单圈: %d)\n", motors[i].zero_position, zero_single_turn);
                    printf("    边界位置（逆时针90度）: %d (单圈: %d)\n", motors[i].boundary_position, boundary_single_turn);
                    printf("    安全范围（单圈）: [%d, %d]\n", boundary_single_turn, zero_single_turn);
                    printf("    编码器配置: 单圈17位（%d counts/圈），90度 = %d counts\n",
                           ENCODER_SINGLE_TURN_COUNTS, BOUNDARY_ANGLE_COUNTS);
                }
                
                /* 驱动状态机使能电机（每个周期都调用，确保控制字被发送） */
                enable_motor(&motors[i]);
                
                /* 调试输出：故障状态 */
                static int fault_debug_printed[EC_MAXSLAVE] = {0};
                if (motors[i].cia402_state == STATE_FAULT && cycle_count % 1000 == 0) {
                    if (fault_debug_printed[motors[i].slave_num] < 5) {  // 只打印前5次
                        printf("[调试] 电机%d: 故障状态 (状态字=0x%04X, bit3=%d, bit7=%d)，正在尝试清除故障...\n",
                               motors[i].slave_num, motors[i].status_word,
                               (motors[i].status_word >> 3) & 1,
                               (motors[i].status_word >> 7) & 1);
                        fault_debug_printed[motors[i].slave_num]++;
                    }
                } else if (motors[i].cia402_state != STATE_FAULT) {
                    /* 故障已清除，重置计数器 */
                    if (fault_debug_printed[motors[i].slave_num] > 0) {
                        printf("[调试] 电机%d: 故障已清除！\n", motors[i].slave_num);
                        fault_debug_printed[motors[i].slave_num] = 0;
                    }
                }
                
                /* 调试输出：如果状态字是 0x02D0，说明是 SWITCH_ON_DISABLED */
                static int debug_printed[EC_MAXSLAVE] = {0};
                if (motors[i].status_word == 0x02D0 && !debug_printed[motors[i].slave_num] && cycle_count % 1000 == 0) {
                    printf("[调试] 电机%d: 状态字=0x%04X, 解析状态=%d (期望=2=SWITCH_ON_DISABLED), bit6=%d\n",
                           motors[i].slave_num, motors[i].status_word, motors[i].cia402_state,
                           (motors[i].status_word >> 6) & 1);
                    if (motors[i].cia402_state != STATE_SWITCH_ON_DISABLED) {
                        printf("[警告] 电机%d: 状态字0x%04X应该被识别为SWITCH_ON_DISABLED (状态2)，但被识别为状态%d\n",
                               motors[i].slave_num, motors[i].status_word, motors[i].cia402_state);
                    }
                    debug_printed[motors[i].slave_num] = 1;
                }
                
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
                
                /* 持续通过PDO设置目标力矩（即使未使能也发送，确保数据准备好） */
                pthread_mutex_lock(&cmd_mutex);
                int16_t target_torque = motors[i].target_torque;
                pthread_mutex_unlock(&cmd_mutex);
                
                /* 应用位置限位 - 已暂时禁用 */
                /* target_torque = apply_torque_limit(motors[i].slave_num, motors[i].actual_position, target_torque); */
                
                /* 持续发送力矩命令和模式（确保PDO数据持续更新） */
                /* set_target_torque_pdo 内部会检查边界并自动将超出边界的力矩置零 */
                set_target_torque_pdo(&motors[i], target_torque);
                set_motor_mode_pdo(&motors[i], MODE_PROFILE_TORQUE);
                set_max_torque_pdo(&motors[i], MAX_TORQUE);
                /* 将目标位置设置为当前位置，防止电机回零 */
                write_s32(motors[i].outputs, motors[i].offset_target_pos, motors[i].actual_position);
                
                /* 确保控制字被发送（enable_motor已经设置，但这里确保PDO发送） */
                /* enable_motor会在每次调用时设置控制字，这里不需要重复设置 */
                
                /* 调试：如果状态是SWITCH_ON_DISABLED，输出详细信息（减少输出频率） */
                static int sw_dis_debug_count[EC_MAXSLAVE] = {0};
                if (motors[i].cia402_state == STATE_SWITCH_ON_DISABLED) {
                    sw_dis_debug_count[motors[i].slave_num]++;
                    if (sw_dis_debug_count[motors[i].slave_num] % 2000 == 0 && sw_dis_debug_count[motors[i].slave_num] <= 10000) {
                        uint16_t cw_value = read_u16(motors[i].outputs, motors[i].offset_control_word);
                        /* 分析状态字的各个位 */
                        int bit4 = (motors[i].status_word >> 4) & 1;  // Voltage enabled
                        int bit5 = (motors[i].status_word >> 5) & 1;  // Quick stop
                        int bit6 = (motors[i].status_word >> 6) & 1;  // Switch on disabled
                        printf("[调试] 电机%d: SW_DIS, 状态字=0x%04X (bit4=%d,bit5=%d,bit6=%d), 控制字=0x%04X, wkc=%d/%d\n", 
                               motors[i].slave_num, motors[i].status_word, bit4, bit5, bit6, cw_value, wkc, expectedWKC);
                    }
                } else if (motors[i].cia402_state != STATE_SWITCH_ON_DISABLED && sw_dis_debug_count[motors[i].slave_num] > 0) {
                    /* 状态改变了，重置计数器 */
                    sw_dis_debug_count[motors[i].slave_num] = 0;
                }
                
                /* 调试：检查写入的值（仅在首次或变化时打印） */
                static int16_t last_sent_torque[EC_MAXSLAVE] = {0};
                if (target_torque != last_sent_torque[motors[i].slave_num] && cycle_count % 200 == 0) {
                    int16_t read_back = read_s16(motors[i].outputs, motors[i].offset_target_torque);
                    uint8_t read_mode = read_u8(motors[i].outputs, motors[i].offset_mode_of_op);
                    printf("[调试] 电机%d: 写入力矩=%d, 读回力矩=%d, 写入模式=%d, 读回模式=%d, 状态=%d\n",
                           motors[i].slave_num, target_torque, read_back, MODE_PROFILE_TORQUE, read_mode,
                           motors[i].cia402_state);
                    last_sent_torque[motors[i].slave_num] = target_torque;
                }
            }
        } else {
            /* WKC不足时，只读取状态，不发送控制字（避免干扰） */
            static int wkc_warn_count = 0;
            if (wkc_warn_count++ % 5000 == 0) {  // 每2.5秒警告一次
                printf("[警告] WKC不足: 期望=%d, 实际=%d, 从站状态可能不正确\n", expectedWKC, wkc);
                /* 检查从站状态 */
                ecx_readstate(&ctx);
                for (int i = 1; i <= ctx.slavecount; i++) {
                    printf("[诊断] 从站 %d: 状态=0x%02X", i, ctx.slavelist[i].state);
                    if (ctx.slavelist[i].state == EC_STATE_OPERATIONAL) {
                        printf(" (OPERATIONAL) ✓\n");
                    } else {
                        printf(" (非OPERATIONAL) ✗\n");
                    }
                }
            }
            
            /* WKC不足时，只尝试读取状态，不发送控制字 */
            for (int i = 0; i < motor_count; i++) {
                update_motor_status(&motors[i]);
            }
        }
        
        /* 每个周期都更新时间（500us = 0.0005s） */
        time += CYCLE_TIME_US / 1000000.0;
        
        /* 每2.5秒（5000个周期）输出一次状态反馈 */
        if (cycle_count % 5000 == 0 && cycle_count > 0) {
            /* 在周期性输出前，强制发送和接收一次，尝试获取最新状态 */
            /* 即使WKC不足，也尝试多次读取，因为可能只是暂时的通信问题 */
            for (int retry = 0; retry < 3; retry++) {
                ecx_send_processdata(&ctx);
                wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
                
                /* 强制更新状态（无论WKC是否满足） */
                for (int i = 0; i < motor_count; i++) {
                    update_motor_status(&motors[i]);
                }
                
                /* 如果WKC满足，跳出重试循环 */
                if (wkc >= expectedWKC) {
                    break;
                }
                
                /* 短暂延迟后重试 */
                if (retry < 2) {
                    usleep(1000);  // 1ms延迟
                }
            }
            
            /* 输出状态反馈 */
            pthread_mutex_lock(&cmd_mutex);
            printf("\n[%.1fs] 状态反馈:\n", time);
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
                
                /* 显示状态名称 */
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
                
                /* 边界保护状态显示 */
                const char *boundary_status = "";
                if (motors[i].boundary_initialized) {
                    int in_range = check_position_in_range(&motors[i]);
                    boundary_status = in_range ? " [安全]" : " [超限]";
                } else {
                    boundary_status = " [未初始化]";
                }
                
                printf("  M%d:%s 力矩=%5d/%5d  位置=%10d  速度=%8.1f  模式=%d[%s,0x%04X]%s\n", 
                       motors[i].slave_num,
                       enabled_mark,
                       motors[i].actual_torque,
                       motors[i].target_torque,
                       motors[i].actual_position,
                       speed,
                       motors[i].mode_display,
                       state_name,
                       motors[i].status_word,
                       boundary_status);
            }
            printf("> ");
            pthread_mutex_unlock(&cmd_mutex);
            fflush(stdout);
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
    
    printf("开始使能流程和位置初始化...\n");
    printf("正在使能电机并初始化位置...\n");
    
    /* 立即开始使能流程：循环执行使能，直到电机使能或达到最大尝试次数 */
    /* 同时读取位置并设置为目标位置，防止电机回零 */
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
                set_motor_mode_pdo(&motors[i], MODE_PROFILE_TORQUE);
                set_max_torque_pdo(&motors[i], MAX_TORQUE);
                static int params_set_init[EC_MAXSLAVE] = {0};
                if (!params_set_init[motors[i].slave_num]) {
                    set_max_motor_speed_sdo(motors[i].slave_num, MAX_MOTOR_SPEED);
                    params_set_init[motors[i].slave_num] = 1;
                }
                
                /* 持续驱动状态机使能 */
                enable_motor(&motors[i]);
                
                /* 设置目标位置（如果还未设置）- 力矩模式下设置为当前位置防止电机移动 */
                /* 同时初始化边界保护：记录零点位置和计算边界位置 */
                if (valid_wkc_count == 1) {
                    int32_t current_pos = motors[i].actual_position;
                    /* 将目标位置设置为当前位置，防止电机回零 */
                    write_s32(motors[i].outputs, motors[i].offset_target_pos, current_pos);
                    
                    /* 初始化边界保护：记录零点位置 */
                    if (!motors[i].boundary_initialized) {
                        motors[i].zero_position = current_pos;
                        /* 计算边界位置：零点逆时针旋转90度 */
                        /* 对于多圈绝对式编码器，需要基于单圈位置计算 */
                        int32_t zero_single_turn = ((current_pos % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                        int32_t boundary_single_turn = (zero_single_turn - BOUNDARY_ANGLE_COUNTS + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                        
                        /* 计算绝对边界位置：保持多圈部分不变，只改变单圈部分 */
                        int32_t multi_turn = current_pos - zero_single_turn;
                        motors[i].boundary_position = multi_turn + boundary_single_turn;
                        
                        motors[i].boundary_initialized = 1;
                        motors[i].in_safe_range = 1;
                        motors[i].saved_torque = 0;
                        
                        printf("  电机%d: 边界保护已初始化\n", motors[i].slave_num);
                        printf("    零点位置: %d (单圈: %d)\n", motors[i].zero_position, zero_single_turn);
                        printf("    边界位置（逆时针90度）: %d (单圈: %d)\n", motors[i].boundary_position, boundary_single_turn);
                        printf("    安全范围（单圈）: [%d, %d]\n", boundary_single_turn, zero_single_turn);
                        printf("    编码器配置: 单圈17位（%d counts/圈），90度 = %d counts\n",
                               ENCODER_SINGLE_TURN_COUNTS, BOUNDARY_ANGLE_COUNTS);
                    }
                    
                    printf("  电机%d: 当前位置=%d，目标位置已设置为%d（防止回零）\n", 
                           motors[i].slave_num, current_pos, current_pos);
                }
                
                /* 持续发送目标位置（保持当前位置）和模式（确保初始化时设置的位置被持续发送） */
                /* 力矩模式下，目标位置应该保持为当前位置，防止电机移动 */
                if (valid_wkc_count == 1) {
                    int32_t current_pos = motors[i].actual_position;
                    write_s32(motors[i].outputs, motors[i].offset_target_pos, current_pos);
                }
                set_motor_mode_pdo(&motors[i], MODE_PROFILE_TORQUE);
                set_max_torque_pdo(&motors[i], MAX_TORQUE);
                
                /* 如果边界未初始化，尝试初始化（在使能流程中） */
                if (!motors[i].boundary_initialized && valid_wkc_count >= 1) {
                    int32_t current_pos = motors[i].actual_position;
                    /* 初始化边界保护：记录零点位置 */
                    motors[i].zero_position = current_pos;
                    /* 计算边界位置：零点逆时针旋转90度 */
                    /* 对于多圈绝对式编码器，需要基于单圈位置计算 */
                    int32_t zero_single_turn = ((current_pos % ENCODER_SINGLE_TURN_COUNTS) + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                    int32_t boundary_single_turn = (zero_single_turn - BOUNDARY_ANGLE_COUNTS + ENCODER_SINGLE_TURN_COUNTS) % ENCODER_SINGLE_TURN_COUNTS;
                    
                    /* 计算绝对边界位置：保持多圈部分不变，只改变单圈部分 */
                    int32_t multi_turn = current_pos - zero_single_turn;
                    motors[i].boundary_position = multi_turn + boundary_single_turn;
                    
                    motors[i].boundary_initialized = 1;
                    motors[i].in_safe_range = 1;
                    motors[i].saved_torque = 0;
                    
                    printf("  电机%d: 边界保护已初始化\n", motors[i].slave_num);
                    printf("    零点位置: %d (单圈: %d)\n", motors[i].zero_position, zero_single_turn);
                    printf("    边界位置（逆时针90度）: %d (单圈: %d)\n", motors[i].boundary_position, boundary_single_turn);
                    printf("    安全范围（单圈）: [%d, %d]\n", boundary_single_turn, zero_single_turn);
                    printf("    编码器配置: 单圈17位（%d counts/圈），90度 = %d counts\n",
                           ENCODER_SINGLE_TURN_COUNTS, BOUNDARY_ANGLE_COUNTS);
                }
                
                /* 持续发送力矩命令 */
                pthread_mutex_lock(&cmd_mutex);
                int16_t target_torque = motors[i].target_torque;
                pthread_mutex_unlock(&cmd_mutex);
                set_target_torque_pdo(&motors[i], target_torque);
            }
            
            /* 检查是否所有电机都已使能 */
            int all_enabled = 1;
            for (int i = 0; i < motor_count; i++) {
                if (motors[i].cia402_state != STATE_OPERATION_ENABLED) {
                    all_enabled = 0;
                    break;
                }
            }
            
            if (all_enabled && valid_wkc_count >= 3) {
                printf("✓ 所有电机已使能，位置初始化完成\n\n");
                break;
            }
        }
        
        enable_attempts++;
        usleep(50000);  // 50ms间隔，更快响应
    }
    
    if (enable_attempts >= max_enable_attempts) {
        printf("警告: 达到最大使能尝试次数（%d次），部分电机可能未使能\n\n", max_enable_attempts);
    }
    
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
