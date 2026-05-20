/**
 * @file motor_debug_tool_with_limit.cpp
 * @brief EtherCAT电机调试工具（带位置限位功能）
 * @details 基于motor_debug_tool.cpp，添加位置限位功能
 * 
 * 功能：
 * 1. 基本电机控制和力矩设置（与motor_debug_tool相同）
 * 2. 支持为每个电机设置位置限位（最小值和最大值）
 * 3. 电机运行到限位时，力矩自动归零
 * 
 * 编译：
 * g++ -o motor_debug_tool motor_debug_tool.cpp \
 *     ../../motor/ec_sample_torque/ec_sample_sea_true.c \
 *     -I../../motor/ec_sample_torque/SOEM/SOEM/include \
 *     -I../../motor/ec_sample_torque \
 *     -L../../motor/ec_sample_torque/build/soem_build \
 *     -lsoem -lm -lpthread -std=c++11
 * 
 * 使用（需要root权限）：
 * sudo ./motor_debug_tool [网络接口]
 * 例如：sudo ./motor_debug_tool enp2s0
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <signal.h>
#include <stdint.h>
#include <math.h>
#include <time.h>
#include <pthread.h>
#include <termios.h>
#include <fcntl.h>
#include <errno.h>

// 包含SOEM头文件
extern "C" {
#include "../../motor/ec_sample_torque/SOEM/SOEM/include/soem/soem.h"
}
#include "../../motor/ec_sample_torque/soem_utlity.h"

// 从ec_sample_sea_true.c复制的常量定义
#define EC_TIMEOUTMON 500
#define CYCLE_TIME_US 500
#define MAX_SLAVES 12
// EC_MAXSLAVE 已在 ec_options.h 中定义，不需要重复定义

#define OBJ_CONTROL_WORD     0x6040
#define OBJ_STATUS_WORD      0x6041
#define OBJ_MODE_OF_OP       0x6060
#define OBJ_MODE_OF_OP_DISP  0x6061
#define OBJ_ACTUAL_POS       0x6064
#define OBJ_TARGET_POS       0x607A
#define OBJ_TARGET_TORQUE    0x6071
#define OBJ_TORQUE_ACTUAL    0x6077
#define OBJ_MAX_TORQUE       0x6072
#define OBJ_MAX_MOTOR_SPEED  0x6080

#define MODE_PROFILE_POSITION  1
#define MODE_PROFILE_VELOCITY  3
#define MODE_PROFILE_TORQUE    4
#define MODE_CSP               8

#define CW_SHUTDOWN           0x0006
#define CW_SWITCH_ON          0x0007
#define CW_DISABLE_VOLTAGE    0x0000
#define CW_QUICK_STOP         0x0002
#define CW_ENABLE_OPERATION   0x000F
#define CW_NEW_SETPOINT       0x001F
#define CW_FAULT_RESET        0x0080

#define STATUS_READY_TO_SWITCH_ON  0x0040
#define STATUS_SWITCHED_ON         0x0021
#define STATUS_OPERATION_ENABLED   0x0237
#define STATUS_FAULT               0x0008

#define MAX_TORQUE 1000
#define MAX_MOTOR_SPEED 100000
#define INIT_WAIT_TIME 3  // EtherCAT初始化等待时间（秒）

// 电机数据结构（简化版）
typedef struct {
    int slave_num;
    uint8_t *inputs;
    uint8_t *outputs;
    int input_size;
    int output_size;
    
    int offset_actual_pos;
    int offset_actual_torque;
    int offset_status_word;
    int offset_mode_disp;
    int offset_target_pos;
    int offset_target_vel;
    int offset_target_torque;
    int offset_max_torque;
    int offset_control_word;
    int offset_mode_of_op;
    
    uint16_t status_word;
    int32_t actual_position;
    int16_t actual_torque;
    int8_t mode_display;
    uint16_t control_word;
    int8_t mode_of_operation;
    int16_t target_torque;
    
    int cia402_state;  // 使用int代替enum，避免作用域问题
    
    int enabled;
    int fault;
    
    // 位置限位功能
    int32_t min_limit;      // 最小位置限制
    int32_t max_limit;      // 最大位置限制
    int limit_enabled;      // 限位功能是否启用（0=禁用，1=启用）
} motor_t;

// 全局变量
static uint8 IOmap[4096];
static int expectedWKC;
static volatile int wkc;
static volatile int stop_program = 0;
static ecx_contextt ctx;
static motor_t motors[EC_MAXSLAVE];
static int motor_count = 0;
static pthread_mutex_t cmd_mutex = PTHREAD_MUTEX_INITIALIZER;

// 辅助函数
static inline int32_t read_s32(uint8_t *data, int offset) {
    if (offset < 0 || data == NULL) return 0;
    return *(int32_t *)(data + offset);
}

static inline uint16_t read_u16(uint8_t *data, int offset) {
    if (offset < 0 || data == NULL) return 0;
    return *(uint16_t *)(data + offset);
}

static inline uint8_t read_u8(uint8_t *data, int offset) {
    if (offset < 0 || data == NULL) return 0;
    return data[offset];
}

static inline int16_t read_s16(uint8_t *data, int offset) {
    if (offset < 0 || data == NULL) return 0;
    return *(int16_t *)(data + offset);
}

static inline void write_s32(uint8_t *data, int offset, int32_t value) {
    if (offset < 0 || data == NULL) return;
    *(int32_t *)(data + offset) = value;
}

static inline void write_u16(uint8_t *data, int offset, uint16_t value) {
    if (offset < 0 || data == NULL) return;
    *(uint16_t *)(data + offset) = value;
}

static inline void write_u8(uint8_t *data, int offset, uint8_t value) {
    if (offset < 0 || data == NULL) return;
    data[offset] = value;
}

static inline void write_s16(uint8_t *data, int offset, int16_t value) {
    if (offset < 0 || data == NULL) return;
    *(int16_t *)(data + offset) = value;
}

// CiA-402状态常量
#define STATE_INIT 0
#define STATE_NOT_READY 1
#define STATE_SWITCH_ON_DISABLED 2
#define STATE_READY_TO_SWITCH_ON 3
#define STATE_SWITCHED_ON 4
#define STATE_OPERATION_ENABLED 5
#define STATE_FAULT 6

// 更新电机状态（完全参照ec_sample_sea_true.c的逻辑）
static void update_motor_status(motor_t *motor) {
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

// 使能电机（完全参照ec_sample_sea_true.c的逻辑）
static void enable_motor(motor_t *motor) {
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
                sequence_cycle[motor->slave_num]++;
                
                /* 尝试先发送Quick stop，然后发送SHUTDOWN */
                if (sequence_cycle[motor->slave_num] % 3 == 1) {
                    /* 第一步：发送 Quick stop (0x0002) 来确保 bit 5 激活 */
                    write_u16(motor->outputs, motor->offset_control_word, CW_QUICK_STOP);
                } else {
                    /* 其他周期：发送 SHUTDOWN (0x0006) */
                    write_u16(motor->outputs, motor->offset_control_word, CW_SHUTDOWN);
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

// 设置电机模式
static void set_motor_mode_pdo(motor_t *motor, int8_t mode) {
    if (!motor || !motor->outputs) return;
    write_u8(motor->outputs, motor->offset_mode_of_op, (uint8_t)mode);
    motor->mode_of_operation = mode;
}

// 检查位置是否超出限位
static int check_position_limit(motor_t *motor, int16_t target_torque) {
    if (!motor || !motor->limit_enabled) {
        return 0;  // 未启用限位，允许所有力矩
    }
    
    int32_t current_pos = motor->actual_position;
    int32_t min_limit = motor->min_limit;
    int32_t max_limit = motor->max_limit;
    
    // 检查是否超出下限
    if (current_pos <= min_limit) {
        // 在下限：只允许正力矩（让电机回到范围内）
        if (target_torque <= 0) {
            return -1;  // 不允许负力矩
        }
        return 0;  // 允许正力矩
    }
    
    // 检查是否超出上限
    if (current_pos >= max_limit) {
        // 在上限：只允许负力矩（让电机回到范围内）
        if (target_torque >= 0) {
            return 1;  // 不允许正力矩
        }
        return 0;  // 允许负力矩
    }
    
    // 在范围内：允许所有力矩
    return 0;
}

// 设置目标力矩（带限位检查）
static void set_target_torque_pdo(motor_t *motor, int16_t torque) {
    if (!motor || !motor->outputs) return;
    
    // 如果启用了限位，检查位置并应用限位
    if (motor->limit_enabled) {
        int limit_status = check_position_limit(motor, torque);
        if (limit_status < 0) {
            // 超出下限且力矩方向错误，力矩归零
            torque = 0;
        } else if (limit_status > 0) {
            // 超出上限且力矩方向错误，力矩归零
            torque = 0;
        }
    }
    
    write_s16(motor->outputs, motor->offset_target_torque, torque);
    motor->target_torque = torque;
}

// 设置最大力矩
static void set_max_torque_pdo(motor_t *motor, uint16_t max_torque) {
    if (!motor || !motor->outputs) return;
    write_u16(motor->outputs, motor->offset_max_torque, max_torque);
}

// 通过SDO设置最大速度
static int set_max_motor_speed_sdo(int slave_num, uint32_t max_speed) {
    if (slave_num < 1 || slave_num > ctx.slavecount) return -1;
    uint32_t speed_u32 = max_speed;
    int wkc = ecx_SDOwrite(&ctx, slave_num, OBJ_MAX_MOTOR_SPEED, 0x00, FALSE,
                           sizeof(uint32_t), &speed_u32, EC_TIMEOUTRXM);
    return (wkc > 0) ? 0 : -1;
}

// 检测PDO偏移
static void detect_pdo_offsets(motor_t *motor) {
    // TxPdo 0x1A02: Position(0), Torque(4), Status(6), Mode(8)
    motor->offset_actual_pos = 0;
    motor->offset_actual_torque = 4;
    motor->offset_status_word = 6;
    motor->offset_mode_disp = 8;
    
    // RxPdo 0x1605: TargetPos(0), TargetVel(4), TargetTorque(8), MaxTorque(10), ControlWord(12), Mode(14)
    motor->offset_target_pos = 0;
    motor->offset_target_vel = 4;
    motor->offset_target_torque = 8;
    motor->offset_max_torque = 10;
    motor->offset_control_word = 12;
    motor->offset_mode_of_op = 14;
}

// 初始化电机结构
static void init_motors(void) {
    printf("[步骤5] 初始化电机结构...\n");
    motor_count = 0;
    
    int max_slaves = (ctx.slavecount > MAX_SLAVES) ? MAX_SLAVES : ctx.slavecount;
    for (int i = 1; i <= max_slaves; i++) {
        ec_slavet *slave = &ctx.slavelist[i];
        if (slave->outputs && slave->inputs) {
            motor_t *motor = &motors[motor_count];
            memset(motor, 0, sizeof(motor_t));
            
            motor->slave_num = i;
            motor->inputs = slave->inputs;
            motor->outputs = slave->outputs;
            motor->input_size = slave->Ibytes;
            motor->output_size = slave->Obytes;
            
            detect_pdo_offsets(motor);
            
            motor->cia402_state = STATE_INIT;
            motor->target_torque = 0;
            
            // 初始化限位字段
            motor->min_limit = 0;
            motor->max_limit = 0;
            motor->limit_enabled = 0;  // 默认禁用限位
            
            motor_count++;
            printf("  电机 %d: 输入=%d 字节, 输出=%d 字节\n", i, slave->Ibytes, slave->Obytes);
        }
    }
    printf("✓ 初始化了 %d 个电机\n\n", motor_count);
}

// 切换到OPERATIONAL状态（完全参照ec_sample_sea_true.c）
static int switch_to_operational_state(void) {
    printf("[步骤6] 切换到OPERATIONAL状态...\n");
    
    // 首先确保所有从站在SAFE_OP状态
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        ctx.slavelist[i].state = EC_STATE_SAFE_OP;
        ecx_writestate(&ctx, i);
    }
    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
    ecx_readstate(&ctx);
    usleep(100000);
    printf("✓ 已进入 SAFE_OP 状态\n\n");
    
    // 关键：在切换到OPERATIONAL之前，确保所有输出PDO字段都正确设置
    // 然后在SAFE_OP状态下发送几次PDO数据，让从站"热身"并验证输出数据格式
    printf("[步骤7] 初始化输出PDO数据并预热通信...\n");
    
    // 确保所有电机的输出字段都正确初始化（在init_motors之后重新确认）
    for (int i = 0; i < motor_count; i++) {
        if (motors[i].outputs) {
            // 使用正确的函数设置所有输出字段
            set_motor_mode_pdo(&motors[i], MODE_PROFILE_TORQUE);
            set_max_torque_pdo(&motors[i], MAX_TORQUE);
            set_target_torque_pdo(&motors[i], 0);  // 初始力矩为0
            
            // 设置目标位置和速度为0
            write_s32(motors[i].outputs, motors[i].offset_target_pos, 0);
            write_s32(motors[i].outputs, motors[i].offset_target_vel, 0);
            
            // 设置控制字为SHUTDOWN（安全状态）
            write_u16(motors[i].outputs, motors[i].offset_control_word, CW_SHUTDOWN);
        }
    }
    
    // 在SAFE_OP状态下发送多次PDO数据，确保所有从站都接收到有效数据
    // 注意：在SAFE_OP状态下，输出PDO数据会被验证，但不会被应用
    // 参考ec_sample.c：在切换状态前让网络同步1秒，持续发送PDO数据
    printf("等待网络同步并预热PDO通信（持续发送PDO数据）...\n");
    int valid_wkc_count = 0;
    int consecutive_valid = 0;
    for (int i = 0; i < 100; i++) {  // 发送100次（约1秒），确保所有从站都收到
        ecx_send_processdata(&ctx);
        int recv_wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        
        // 检查WKC，如果WKC满足期望值，说明数据被正确接收
        if (recv_wkc >= expectedWKC) {
            valid_wkc_count++;
            consecutive_valid++;
        } else {
            consecutive_valid = 0;
        }
        
        // 每100ms检查一次从站状态，确保没有错误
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
    
    // 最终检查所有从站状态，确保都在SAFE_OP且没有错误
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
    
    // 然后切换到OPERATIONAL状态（参考ec_sample_sea_three.c）
    printf("[步骤8] 切换到 OPERATIONAL 状态...\n");
    ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(&ctx, 0);
    
    // 等待状态转换，持续发送PDO数据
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
    
    // 主站已进入OPERATIONAL，等待并检查从站状态，并实现重试机制
    printf("  检查从站状态并尝试恢复...\n");
    const int MAX_RETRY_ATTEMPTS = 5;  // 最大重试次数
    int retry_count = 0;
    int all_operational = 0;
    
    while (retry_count < MAX_RETRY_ATTEMPTS && !all_operational) {
        ecx_readstate(&ctx);
        all_operational = 1;
        
        // 检查所有从站状态
        for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
            ec_slavet *slave = &ctx.slavelist[i];
            
            if (slave->state != EC_STATE_OPERATIONAL) {
                all_operational = 0;
                
                // 根据从站状态采用不同的恢复策略
                if (slave->state == (EC_STATE_SAFE_OP | EC_STATE_ERROR)) {
                    // SAFE_OP + ERROR: 先发送ACK清除错误标志
                    printf("  [重试 %d/%d] 从站 %d 处于 SAFE_OP+ERROR (0x%02X)，尝试ACK...\n",
                           retry_count + 1, MAX_RETRY_ATTEMPTS, i, slave->state);
                    slave->state = EC_STATE_SAFE_OP | EC_STATE_ACK;
                    ecx_writestate(&ctx, i);
                    usleep(100000);  // 等待100ms
                }
                else if (slave->state == EC_STATE_SAFE_OP) {
                    // SAFE_OP: 直接切换到OPERATIONAL
                    printf("  [重试 %d/%d] 从站 %d 处于 SAFE_OP (0x%02X)，切换到OPERATIONAL...\n",
                           retry_count + 1, MAX_RETRY_ATTEMPTS, i, slave->state);
                    slave->state = EC_STATE_OPERATIONAL;
                    ecx_writestate(&ctx, i);
                }
                else if (slave->state > EC_STATE_NONE) {
                    // 其他错误状态: 尝试重新配置从站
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
                    // 从站状态为NONE或更差: 检查是否丢失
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
            // 发送PDO数据，让从站有机会响应状态变化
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
    
    // 最终检查状态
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
        // 不再返回-1，允许程序继续运行，但在运行时监控状态
    }
    
    printf("✓ 已进入 OPERATIONAL 状态\n\n");
    return 0;
}

// 初始化EtherCAT（完全参照ec_sample_sea_true.c）
static int init_ethercat(const char *ifname) {
    ec_groupt *group;
    
    printf("[步骤1] 初始化EtherCAT网络接口: %s\n", ifname);
    if (ecx_init(&ctx, ifname) <= 0) {
        fprintf(stderr, "[错误] 无法初始化EtherCAT主站\n");
        return -1;
    }
    printf("✓ EtherCAT主站初始化成功\n\n");
    
    printf("[步骤2] 扫描从站...\n");
    if (ecx_config_init(&ctx) <= 0) {
        fprintf(stderr, "[错误] 未找到从站\n");
        ecx_close(&ctx);
        return -1;
    }
    printf("✓ 找到 %d 个从站\n", ctx.slavecount);
    if (ctx.slavecount > MAX_SLAVES) {
        printf("⚠️  警告: 找到 %d 个从站，最多支持 %d 个，将只使用前 %d 个\n", 
               ctx.slavecount, MAX_SLAVES, MAX_SLAVES);
    }
    printf("\n");
    
    printf("[步骤3] 配置PDO（使用0x1605 RxPdo和0x1A02 TxPdo）...\n");
    
    // 配置PDO：使用Fixed PDO 0x1605（包含Mode of Operation）和0x1A02（包含Torque Actual）
    int max_slaves = (ctx.slavecount > MAX_SLAVES) ? MAX_SLAVES : ctx.slavecount;
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        ec_slavet *slave = &ctx.slavelist[i];
        printf("  配置从站 %d 的PDO...\n", i);
        
        // 切换到PRE_OP状态进行PDO配置
        slave->state = EC_STATE_PRE_OP;
        ecx_writestate(&ctx, i);
        ecx_statecheck(&ctx, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE * 2);
        ecx_readstate(&ctx);
        usleep(200000);
        
        // 清空现有的PDO Assignment
        clear_pdo_assignments(&ctx, i, ECT_SDO_TXPDOASSIGN);
        clear_pdo_assignments(&ctx, i, ECT_SDO_RXPDOASSIGN);
        
        // 注意：0x1605和0x1A02都是Fixed="1"的预定义PDO，不需要配置映射，只需要分配
        // 配置PDO Assignment
        uint32_t rxpdo_list[] = { 0x1605 };  // Fixed RxPdo，包含Mode of Operation和Target Torque
        uint32_t txpdo_list[] = { 0x1A02 };  // Fixed TxPdo，包含Torque Actual Value
        write_pdo_assignments(&ctx, i, ECT_SDO_RXPDOASSIGN, rxpdo_list, 1);
        write_pdo_assignments(&ctx, i, ECT_SDO_TXPDOASSIGN, txpdo_list, 1);
        
        printf("  ✓ 从站 %d PDO配置完成（RxPdo: 0x1605, TxPdo: 0x1A02）\n", i);
        
        // 在PRE_OP状态下通过SDO设置模式为Profile Torque（模式4）
        int8_t mode_torque = MODE_PROFILE_TORQUE;
        int wkc_mode = ecx_SDOwrite(&ctx, i, OBJ_MODE_OF_OP, 0x00, FALSE,
                                    sizeof(int8_t), &mode_torque, EC_TIMEOUTRXM);
        if (wkc_mode > 0) {
            printf("  ✓ 从站 %d 模式已设置为 Profile Torque (模式4)\n", i);
        } else {
            printf("  ⚠️  从站 %d 模式设置失败，将在运行时通过PDO设置\n", i);
        }
        
        // 设置Max Motor Speed（Profile Torque模式需要速度限制才能转动）
        int ret_speed = set_max_motor_speed_sdo(i, MAX_MOTOR_SPEED);
        if (ret_speed == 0) {
            printf("  ✓ 从站 %d Max Motor Speed 已设置为 %u\n", i, MAX_MOTOR_SPEED);
        } else {
            printf("  ⚠️  从站 %d Max Motor Speed 设置失败\n", i);
        }
        
        // 切换回SAFE_OP状态
        slave->state = EC_STATE_SAFE_OP;
        ecx_writestate(&ctx, i);
        ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
        ecx_readstate(&ctx);
        usleep(200000);
    }
    
    // 重新扫描从站配置以更新PDO大小（必须在PDO配置后调用）
    ecx_config_init(&ctx);
    
    // ecx_config_init可能会重置从站状态，需要重新读取状态
    ecx_readstate(&ctx);
    
    // 关键：在ecx_config_map_group之前，需要将所有从站切换到PRE_OP状态
    // ecx_config_map_group内部会尝试将从站从PRE_OP切换到SAFE_OP
    // 如果从站已经在SAFE_OP，可能导致状态混乱
    printf("  将所有从站切换到PRE_OP状态（准备进行PDO映射）...\n");
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        ctx.slavelist[i].state = EC_STATE_PRE_OP;
        ecx_writestate(&ctx, i);
    }
    ecx_statecheck(&ctx, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE * 2);
    ecx_readstate(&ctx);
    usleep(100000);
    
    // 关键：在ecx_config_map_group之前，先清零IOmap并初始化输出数据
    // 这确保从站在进入SAFE_OP时接收到的是有效的输出数据
    memset(IOmap, 0, sizeof(IOmap));
    
    group = &ctx.grouplist[0];
    ecx_config_map_group(&ctx, IOmap, 0);
    expectedWKC = (group->outputsWKC * 2) + group->inputsWKC;
    printf("✓ PDO映射完成\n");
    printf("  输出: %d 字节, 输入: %d 字节\n", group->Obytes, group->Ibytes);
    printf("  outputsWKC: %d, inputsWKC: %d\n", group->outputsWKC, group->inputsWKC);
    printf("  期望 WKC: %d (计算公式: outputsWKC*2 + inputsWKC = %d*2 + %d)\n\n", 
           expectedWKC, group->outputsWKC, group->inputsWKC);
    
    // 关键：在ecx_config_map_group之后立即初始化输出PDO缓冲区
    // ecx_config_map_group会将从站切换到SAFE_OP，从站会立即检查输出PDO数据
    // 必须在从站进入SAFE_OP之前或之后立即初始化输出缓冲区，确保数据有效
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        if (ctx.slavelist[i].outputs) {
            // 清零整个输出缓冲区
            memset(ctx.slavelist[i].outputs, 0, ctx.slavelist[i].Obytes);
            
            // RxPdo 0x1605 结构（16字节）：
            // offset 0:  Target Position (4 bytes) - 初始化为0
            // offset 4:  Target Velocity (4 bytes) - 初始化为0
            // offset 8:  Target Torque (2 bytes) - 初始化为0
            // offset 10: Max Torque (2 bytes)
            // offset 12: Control word (2 bytes)
            // offset 14: Mode of operation (1 byte)
            // offset 15: Padding (1 byte)
            
            // 初始化目标位置为0（32位整数，小端序）
            int32_t *target_pos = (int32_t*)(ctx.slavelist[i].outputs + 0);
            *target_pos = 0;
            
            // 初始化目标速度为0（32位整数，小端序）
            int32_t *target_vel = (int32_t*)(ctx.slavelist[i].outputs + 4);
            *target_vel = 0;
            
            // 初始化目标力矩为0（16位整数，小端序）
            int16_t *target_torque = (int16_t*)(ctx.slavelist[i].outputs + 8);
            *target_torque = 0;
            
            // 初始化最大力矩限制
            uint16_t *max_torque = (uint16_t*)(ctx.slavelist[i].outputs + 10);
            *max_torque = MAX_TORQUE;
            
            // 初始化控制字为SHUTDOWN（安全状态）
            uint16_t *control_word = (uint16_t*)(ctx.slavelist[i].outputs + 12);
            *control_word = CW_SHUTDOWN;
            
            // 初始化模式为Profile Torque
            uint8_t *mode = (uint8_t*)(ctx.slavelist[i].outputs + 14);
            *mode = MODE_PROFILE_TORQUE;
        }
    }
    
    // 关键：ecx_config_map_group会将从站从PRE_OP切换到SAFE_OP
    // 此时需要立即发送正确的输出PDO数据，确保从站接收到有效数据
    ecx_readstate(&ctx);
    printf("  映射后检查从站状态...\n");
    for (int i = 1; i <= ctx.slavecount && i <= MAX_SLAVES; i++) {
        printf("    从站 %d 状态: 0x%02X, 错误码: 0x%04X\n", 
               i, ctx.slavelist[i].state, ctx.slavelist[i].ALstatuscode);
    }
    
    // 立即发送多次PDO数据，让从站能够接收到有效的输出数据并验证
    printf("  发送初始PDO数据以验证输出配置...\n");
    for (int i = 0; i < 20; i++) {
        ecx_send_processdata(&ctx);
        int wkc_test = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        
        // 每5次检查一次状态
        if (i % 5 == 4) {
            ecx_readstate(&ctx);
            int all_ok = 1;
            for (int j = 1; j <= ctx.slavecount && j <= MAX_SLAVES; j++) {
                if (ctx.slavelist[j].ALstatuscode != 0x0000) {
                    all_ok = 0;
                }
            }
            if (all_ok && wkc_test >= expectedWKC) {
                printf("    ✓ 所有从站输出PDO数据验证通过 (WKC=%d)\n", wkc_test);
                break;
            }
        }
        usleep(10000);
    }
    
    // 最终检查状态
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
    
    printf("[步骤4] 配置分布式时钟...\n");
    ecx_configdc(&ctx);
    printf("✓ 分布式时钟配置完成\n\n");
    
    // 让网络同步时钟（参考ec_sample.c）
    printf("等待网络同步时钟（1秒）...\n");
    usleep(1000000);  // 1秒，让网络同步时钟
    printf("✓ 网络同步完成\n\n");
    
    return 0;
}

// 信号处理
static void sigint_handler(int sig) {
    (void)sig;
    stop_program = 1;
    printf("\n[电机调试工具] 收到退出信号，正在关闭...\n");
}

// 打印电机状态
static void print_status(void) {
    printf("\n═══════════════════════════════════════════════════════\n");
    printf("                  电机状态\n");
    printf("═══════════════════════════════════════════════════════\n");
    for (int i = 0; i < motor_count; i++) {
        printf("电机 %d:\n", motors[i].slave_num);
        printf("  目标力矩: %d\n", motors[i].target_torque);
        printf("  实际力矩: %d\n", motors[i].actual_torque);
        printf("  实际位置: %d\n", motors[i].actual_position);
        if (motors[i].limit_enabled) {
            const char *limit_status = "";
            if (motors[i].actual_position <= motors[i].min_limit) {
                limit_status = " [到达下限]";
            } else if (motors[i].actual_position >= motors[i].max_limit) {
                limit_status = " [到达上限]";
            } else {
                limit_status = " [在范围内]";
            }
            printf("  位置限位: [%d, %d] %s\n", (int)motors[i].min_limit, (int)motors[i].max_limit, limit_status);
        } else {
            printf("  位置限位: 未设置\n");
        }
        printf("  状态字: 0x%04X\n", motors[i].status_word);
        printf("  模式显示: %d", motors[i].mode_display);
        if (motors[i].mode_display == MODE_PROFILE_TORQUE) {
            printf(" (Profile Torque) ✓\n");
        } else {
            printf(" (期望=4) ✗\n");
        }
        printf("  CiA-402状态: ");
        switch (motors[i].cia402_state) {
            case STATE_OPERATION_ENABLED: printf("已使能 ✓\n"); break;
            case STATE_SWITCH_ON_DISABLED: printf("SWITCH_ON_DISABLED ✗\n"); break;
            case STATE_READY_TO_SWITCH_ON: printf("READY_TO_SWITCH_ON\n"); break;
            case STATE_SWITCHED_ON: printf("SWITCHED_ON\n"); break;
            case STATE_FAULT: printf("故障 ✗\n"); break;
            default: printf("状态%d\n", motors[i].cia402_state); break;
        }
        if (i < motor_count - 1) printf("\n");
    }
    printf("═══════════════════════════════════════════════════════\n");
    printf("\n> ");
    fflush(stdout);
}

// 控制循环线程
static void* control_loop_thread(void *arg) {
    (void)arg;
    
    while (!stop_program) {
        ecx_send_processdata(&ctx);
        wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        
        if (wkc >= expectedWKC) {
            for (int i = 0; i < motor_count; i++) {
                update_motor_status(&motors[i]);
                
                set_motor_mode_pdo(&motors[i], MODE_PROFILE_TORQUE);
                set_max_torque_pdo(&motors[i], MAX_TORQUE);
                
                static int speed_set[EC_MAXSLAVE] = {0};
                if (!speed_set[motors[i].slave_num]) {
                    set_max_motor_speed_sdo(motors[i].slave_num, MAX_MOTOR_SPEED);
                    speed_set[motors[i].slave_num] = 1;
                }
                
                enable_motor(&motors[i]);
                
                pthread_mutex_lock(&cmd_mutex);
                int16_t target_torque = motors[i].target_torque;
                pthread_mutex_unlock(&cmd_mutex);
                
                set_target_torque_pdo(&motors[i], target_torque);
                write_s32(motors[i].outputs, motors[i].offset_target_pos, motors[i].actual_position);
            }
        }
        
        usleep(CYCLE_TIME_US);
    }
    
    return NULL;
}

int main(int argc, char *argv[]) {
    const char *ifname = "enp2s0";
    
    if (argc >= 2) {
        ifname = argv[1];
    }
    
    printf("========== EtherCAT 电机调试工具 ==========\n");
    printf("网络接口: %s\n", ifname);
    printf("⚠️  注意：需要root权限运行（sudo）\n");
    printf("⚠️  注意：EtherCAT初始化需要充分时间\n\n");
    
    signal(SIGINT, sigint_handler);
    signal(SIGTERM, sigint_handler);
    
    printf("[初始化] 等待 %d 秒以确保充分初始化...\n", INIT_WAIT_TIME);
    for (int i = INIT_WAIT_TIME; i > 0; i--) {
        printf("  %d 秒...\n", i);
        sleep(1);
    }
    
    if (init_ethercat(ifname) != 0) {
        return -1;
    }
    
    init_motors();
    
    if (switch_to_operational_state() != 0) {
        return -1;
    }
    
    printf("开始使能流程和位置初始化...\n");
    printf("正在使能电机并初始化位置...\n");
    
    // 立即开始使能流程：循环执行使能，直到电机使能或达到最大尝试次数
    // 同时读取位置并设置为目标位置，防止电机回零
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
                
                // 设置模式和参数
                set_motor_mode_pdo(&motors[i], MODE_PROFILE_TORQUE);
                set_max_torque_pdo(&motors[i], MAX_TORQUE);
                static int params_set_init[EC_MAXSLAVE] = {0};
                if (!params_set_init[motors[i].slave_num]) {
                    set_max_motor_speed_sdo(motors[i].slave_num, MAX_MOTOR_SPEED);
                    params_set_init[motors[i].slave_num] = 1;
                }
                
                // 持续驱动状态机使能
                enable_motor(&motors[i]);
                
                // 设置目标位置（如果还未设置）- 力矩模式下设置为当前位置防止电机移动
                if (valid_wkc_count == 1) {
                    int32_t current_pos = motors[i].actual_position;
                    // 将目标位置设置为当前位置，防止电机回零
                    write_s32(motors[i].outputs, motors[i].offset_target_pos, current_pos);
                    printf("  电机%d: 当前位置=%d，目标位置已设置为%d（防止回零）\n", 
                           motors[i].slave_num, current_pos, current_pos);
                }
                
                // 持续发送目标位置（保持当前位置）和模式（确保初始化时设置的位置被持续发送）
                // 力矩模式下，目标位置应该保持为当前位置，防止电机移动
                if (valid_wkc_count == 1) {
                    int32_t current_pos = motors[i].actual_position;
                    write_s32(motors[i].outputs, motors[i].offset_target_pos, current_pos);
                }
                set_motor_mode_pdo(&motors[i], MODE_PROFILE_TORQUE);
                set_max_torque_pdo(&motors[i], MAX_TORQUE);
                
                // 持续发送力矩命令
                pthread_mutex_lock(&cmd_mutex);
                int16_t target_torque = motors[i].target_torque;
                pthread_mutex_unlock(&cmd_mutex);
                set_target_torque_pdo(&motors[i], target_torque);
            }
            
            // 检查是否所有电机都已使能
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
    
    // 启动控制循环线程
    pthread_t control_thread;
    pthread_create(&control_thread, NULL, control_loop_thread, NULL);
    
    // 命令处理
    printf("═══════════════════════════════════════════════════════\n");
    printf("                   命令帮助\n");
    printf("═══════════════════════════════════════════════════════\n");
    printf("  torque <id> <t>    - 设置电机力矩（id: 1-%d, t: 力矩值）\n", motor_count);
    printf("  torqueall <t>      - 所有电机设置相同力矩\n");
    printf("  limit <id> <min> <max>  - 设置电机位置限位（id: 1-%d）\n", motor_count);
    printf("  limit <id> disable - 禁用电机限位\n");
    printf("  status             - 显示所有电机状态\n");
    printf("  help               - 显示帮助信息\n");
    printf("  quit               - 退出程序\n");
    printf("═══════════════════════════════════════════════════════\n\n");
    
    char line[256];
    printf("> ");
    fflush(stdout);
    
    while (!stop_program && fgets(line, sizeof(line), stdin)) {
        char cmd[64];
        int motor_id;
        int16_t torque;
        
        line[strcspn(line, "\n")] = 0;
        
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
        
        if (strcmp(cmd, "quit") == 0 || strcmp(cmd, "q") == 0) {
            break;
        } else if (strcmp(cmd, "status") == 0 || strcmp(cmd, "s") == 0) {
            print_status();
        } else if (strncmp(cmd, "torque", 6) == 0) {
            if (sscanf(line, "torque %d %hd", &motor_id, &torque) == 2) {
                if (motor_id >= 1 && motor_id <= motor_count) {
                    pthread_mutex_lock(&cmd_mutex);
                    motors[motor_id - 1].target_torque = torque;
                    pthread_mutex_unlock(&cmd_mutex);
                    printf("[设置] 电机 %d 目标力矩: %d\n> ", motor_id, torque);
                    fflush(stdout);
                } else {
                    printf("[错误] 电机ID必须在1-%d之间\n> ", motor_count);
                    fflush(stdout);
                }
            } else {
                printf("[错误] 用法: torque <id> <torque>\n> ");
                fflush(stdout);
            }
        } else if (strncmp(cmd, "torqueall", 9) == 0) {
            if (sscanf(line, "torqueall %hd", &torque) == 1) {
                pthread_mutex_lock(&cmd_mutex);
                for (int i = 0; i < motor_count; i++) {
                    motors[i].target_torque = torque;
                }
                pthread_mutex_unlock(&cmd_mutex);
                printf("[设置] 所有电机目标力矩: %d\n> ", torque);
                fflush(stdout);
            } else {
                printf("[错误] 用法: torqueall <torque>\n> ");
                fflush(stdout);
            }
        } else if (strncmp(cmd, "limit", 5) == 0) {
            int32_t min_limit, max_limit;
            if (sscanf(line, "limit %d %d %d", &motor_id, (int*)&min_limit, (int*)&max_limit) == 3) {
                if (motor_id >= 1 && motor_id <= motor_count) {
                    pthread_mutex_lock(&cmd_mutex);
                    motors[motor_id - 1].min_limit = min_limit;
                    motors[motor_id - 1].max_limit = max_limit;
                    motors[motor_id - 1].limit_enabled = 1;
                    pthread_mutex_unlock(&cmd_mutex);
                    printf("[设置] 电机 %d 限位: [%d, %d] (已启用)\n> ", motor_id, (int)min_limit, (int)max_limit);
                    fflush(stdout);
                } else {
                    printf("[错误] 电机ID必须在1-%d之间\n> ", motor_count);
                    fflush(stdout);
                }
            } else if (sscanf(line, "limit %d disable", &motor_id) == 1) {
                if (motor_id >= 1 && motor_id <= motor_count) {
                    pthread_mutex_lock(&cmd_mutex);
                    motors[motor_id - 1].limit_enabled = 0;
                    pthread_mutex_unlock(&cmd_mutex);
                    printf("[设置] 电机 %d 限位已禁用\n> ", motor_id);
                    fflush(stdout);
                } else {
                    printf("[错误] 电机ID必须在1-%d之间\n> ", motor_count);
                    fflush(stdout);
                }
            } else {
                printf("[错误] 用法: limit <id> <min> <max> 或 limit <id> disable\n> ");
                fflush(stdout);
            }
        } else if (strcmp(cmd, "help") == 0 || strcmp(cmd, "h") == 0) {
            printf("═══════════════════════════════════════════════════════\n");
            printf("                   命令帮助\n");
            printf("═══════════════════════════════════════════════════════\n");
            printf("  torque <id> <t>    - 设置电机力矩\n");
            printf("  torqueall <t>      - 所有电机设置相同力矩\n");
            printf("  limit <id> <min> <max>  - 设置电机位置限位\n");
            printf("  limit <id> disable - 禁用电机限位\n");
            printf("  status             - 显示所有电机状态\n");
            printf("  help               - 显示帮助信息\n");
            printf("  quit               - 退出程序\n");
            printf("═══════════════════════════════════════════════════════\n");
            printf("> ");
            fflush(stdout);
        } else {
            printf("[错误] 未知命令: %s (输入 'help' 查看帮助)\n> ", cmd);
            fflush(stdout);
        }
    }
    
    stop_program = 1;
    pthread_join(control_thread, NULL);
    
    printf("\n[关闭] 正在关闭EtherCAT...\n");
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
