/*
 * ec_sample_sea_three_up_down.c
 * 
 * 基于 SOEM 的 SEA 驱动器三电机自动循环正反转力矩控制示例
 * 
 * 功能：
 * 1. 同时控制三个电机（从站1、2、3）
 * 2. 使用 Profile Torque 模式 (模式4)
 * 3. 自动循环正反转力矩：正转力矩+50，反转力矩-50，每3秒切换
 * 4. 位置限制在±100000范围内，达到限制时停止力矩输出
 * 
 * PDO 映射配置（与 ec_sample_sea_three.c 相同）：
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
 * gcc -o ec_sample_sea_three_up_down ec_sample_sea_three_up_down.c -I../../include -L../../build -lsoem -lm
 * 
 * 使用：
 * sudo ./ec_sample_sea_three_up_down enp2s0
 * 
 * 按 Ctrl+C 退出程序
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
#define CYCLE_TIME_US 500  // 500us 周期 (2000Hz)

/* 力矩控制参数 */
#define POSITION_LIMIT_POSITIVE   100000 // 正方向位置限制（counts）
#define POSITION_LIMIT_NEGATIVE   -100000 // 负方向位置限制（counts）

/* 每个电机的固定持续力矩 */
#define TORQUE_MOTOR1            20     // 电机1的持续力矩
#define TORQUE_MOTOR2            30     // 电机2的持续力矩
#define TORQUE_MOTOR3            70     // 电机3的持续力矩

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
#define OBJ_PROFILE_VELOCITY 0x6081
#define OBJ_PROFILE_ACCEL    0x6083
#define OBJ_PROFILE_DECEL    0x6084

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

/* 位置控制参数 */
#define DEFAULT_PROFILE_VELOCITY   25000   // 提高速度（原10000）
#define DEFAULT_PROFILE_ACCEL      100000  // 提高加速度（原50000）
#define DEFAULT_PROFILE_DECEL      100000  // 提高减速度（原50000）
#define DEFAULT_MAX_TORQUE         1000
#define POSITION_TOLERANCE         10
#define MAX_POSITION_ERROR         1000000

/* 轨迹规划参数 */
#define TRAJ_MAX_VELOCITY_COUNTS_PER_SEC  15000  // 提高轨迹规划速度（原5000）
// 每个周期最大位置增量计算：速度(counts/s) * 周期时间(s)
// = 15000 * (500/1000000) = 7.5 counts/cycle，取整为8
#define TRAJ_MAX_INCREMENT_PER_CYCLE      8      // 提高每周期增量（原2）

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
    
    /* 状态 */
    uint16_t status_word;
    int32_t actual_position;
    int32_t target_position;
    int16_t actual_torque;
    int16_t target_torque;        // 目标力矩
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
    int position_reached;
} motor_t;

static motor_t motors[EC_MAXSLAVE];
static int motor_count = 0;
static int motor_enabled_safe[EC_MAXSLAVE] = {0};
static int motor_enabled_printed[EC_MAXSLAVE] = {0};
static int32_t last_target_positions[EC_MAXSLAVE] = {0};
static int setpoint_state[EC_MAXSLAVE] = {0};

/* 力矩控制状态 - 每个电机独立控制 */
static int motor_stopped[EC_MAXSLAVE] = {0};  // 每个电机是否已停止（到达位置限制）

/* ========================= 辅助函数 ========================= */

static inline int32_t read_s32(uint8_t *data, int offset)
{
    if (offset < 0 || data == NULL) return 0;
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
    motor->offset_actual_pos = 0;
    motor->offset_actual_torque = 4;
    motor->offset_status_word = 6;
    motor->offset_mode_disp = 8;
    motor->offset_target_pos = 0;
    motor->offset_target_vel = 4;
    motor->offset_target_torque = 8;
    motor->offset_max_torque = 10;
    motor->offset_control_word = 12;
    motor->offset_mode_of_op = 14;
}

/* 更新电机状态（从PDO读取） */
static void update_motor_status(motor_t *motor)
{
    if (!motor || !motor->inputs) return;
    
    motor->status_word = read_u16(motor->inputs, motor->offset_status_word);
    motor->actual_position = read_s32(motor->inputs, motor->offset_actual_pos);
    motor->actual_torque = read_s16(motor->inputs, motor->offset_actual_torque);
    motor->mode_display = read_u8(motor->inputs, motor->offset_mode_disp);
    
    int32_t error = abs(motor->actual_position - motor->target_position);
    motor->position_reached = (error <= POSITION_TOLERANCE);
    
    /* 更新CiA-402状态机状态 */
    if (motor->status_word & 0x0008) {
        motor->cia402_state = STATE_FAULT;
        motor->fault = 1;
    } else if ((motor->status_word & 0x004F) == 0x0000) {
        motor->cia402_state = STATE_NOT_READY;
        motor->fault = 0;
    } else if ((motor->status_word & 0x004F) == 0x0040) {
        motor->cia402_state = STATE_SWITCH_ON_DISABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x0021) {
        motor->cia402_state = STATE_READY_TO_SWITCH_ON;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x0023) {
        motor->cia402_state = STATE_SWITCHED_ON;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x0027) {
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x0037) {
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x027F) == 0x0237) {
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) == 0x006B || (motor->status_word & 0x006F) == 0x026B) {
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else if ((motor->status_word & 0x006F) >= 0x0027) {
        motor->cia402_state = STATE_OPERATION_ENABLED;
        motor->fault = 0;
    } else {
        if ((motor->status_word & 0x0004)) {
            motor->cia402_state = STATE_OPERATION_ENABLED;
            motor->fault = 0;
        } else if ((motor->status_word & 0x0040)) {
            motor->cia402_state = STATE_SWITCH_ON_DISABLED;
            motor->fault = 0;
        } else if ((motor->status_word & 0x006F) == 0x0021) {
            motor->cia402_state = STATE_READY_TO_SWITCH_ON;
            motor->fault = 0;
        } else if ((motor->status_word & 0x006F) == 0x0023) {
            motor->cia402_state = STATE_SWITCHED_ON;
            motor->fault = 0;
        } else {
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

/* 通过PDO设置目标力矩 */
static void set_target_torque_pdo(motor_t *motor, int16_t torque)
{
    if (!motor || !motor->outputs) return;
    write_s16(motor->outputs, motor->offset_target_torque, torque);
    motor->target_torque = torque;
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

/* 通过SDO设置Profile Velocity */
static int set_profile_velocity_sdo(motor_t *motor, uint32_t velocity)
{
    if (!motor || motor->slave_num < 1 || motor->slave_num > ctx.slavecount) {
        return -1;
    }
    uint32_t velocity_u32 = velocity;
    int wkc = ecx_SDOwrite(&ctx, motor->slave_num, OBJ_PROFILE_VELOCITY, 0x00, FALSE,
                           sizeof(uint32_t), &velocity_u32, EC_TIMEOUTRXM);
    return (wkc > 0) ? 0 : -1;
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
    return (wkc > 0) ? 0 : -1;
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
    return (wkc > 0) ? 0 : -1;
}

/* 通过SDO设置电机模式 */
static int set_motor_mode_sdo(int slave_num, int8_t mode)
{
    if (slave_num < 1 || slave_num > ctx.slavecount) {
        return -1;
    }
    int8_t mode_s8 = (int8_t)mode;
    int wkc = ecx_SDOwrite(&ctx, slave_num, OBJ_MODE_OF_OP, 0x00, FALSE,
                           sizeof(int8_t), &mode_s8, EC_TIMEOUTRXM);
    return (wkc > 0) ? 0 : -1;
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
    printf("✓ 找到 %d 个从站\n\n", ctx.slavecount);
    
    printf("Step 3: 配置PDO（使用0x1605 RxPdo和0x1A02 TxPdo）...\n");
    
    for (int i = 1; i <= ctx.slavecount && i <= 3; i++) {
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
        
        int ret_mode = set_motor_mode_sdo(i, MODE_PROFILE_TORQUE);
        if (ret_mode == 0) {
            printf("  ✓ 从站 %d 模式已设置为 Profile Torque (模式4)\n", i);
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
    
    int max_slaves = (ctx.slavecount < 3) ? ctx.slavecount : 3;
    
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
        motors[motor_count].target_torque = 0;
        motors[motor_count].mode_of_operation = MODE_PROFILE_TORQUE;
        motors[motor_count].profile_velocity = DEFAULT_PROFILE_VELOCITY;
        motors[motor_count].max_torque = DEFAULT_MAX_TORQUE;
        motors[motor_count].position_reached = 0;
        
        last_target_positions[i] = 0;
        setpoint_state[i] = 0;
        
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
    
    for (int i = 1; i <= ctx.slavecount && i <= 3; i++) {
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
    fprintf(stderr, "\n收到中断信号，正在关闭...\n");
    fflush(stderr);
}

/* ========================= 主控制循环 ========================= */

static void run_control_loop(void)
{
    int cycle_count = 0;
    double time = 0.0;
    
    printf("========================================\n");
    printf("开始主循环（Profile Torque 力矩控制模式）\n");
    printf("持续施加固定力矩：M1=20, M2=30, M3=70\n");
    printf("位置限制：±100000 counts（到达限制后停止）\n");
    printf("按 Ctrl+C 退出程序\n");
    printf("========================================\n\n");
    
    while (!stop_program) {
        ecx_send_processdata(&ctx);
        wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
        cycle_count++;
        
        if (stop_program) {
            break;
        }
        
        if (wkc >= expectedWKC) {
            /* 处理每个电机 - 每个电机独立控制方向 */
            for (int i = 0; i < motor_count; i++) {
                int slave_idx = motors[i].slave_num;
                update_motor_status(&motors[i]);
                
                /* 设置模式和参数（只设置一次） */
                if ((motors[i].cia402_state == STATE_READY_TO_SWITCH_ON ||
                     motors[i].cia402_state == STATE_SWITCHED_ON ||
                     motors[i].cia402_state == STATE_OPERATION_ENABLED) && 
                    !motor_enabled_safe[i]) {
                    set_motor_mode_pdo(&motors[i], MODE_PROFILE_TORQUE);
                    /* 设置最大力矩限制（需大于目标力矩） */
                    set_max_torque_pdo(&motors[i], motors[i].max_torque);
                }
                
                enable_motor(&motors[i]);
                
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED && !motor_enabled_safe[i]) {
                    motor_enabled_safe[i] = 1;
                }
                
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED && 
                    motor_enabled_safe[i] && 
                    !motor_enabled_printed[motors[i].slave_num]) {
                    motor_enabled_printed[motors[i].slave_num] = 1;
                    const char *mode_name = (motors[i].mode_display == MODE_PROFILE_TORQUE) ? 
                        "Profile Torque" : "Unknown";
                    printf("✓ 电机%d已使能，模式=%d (%s)，状态字=0x%04X\n", 
                           motors[i].slave_num, motors[i].mode_display, mode_name, motors[i].status_word);
                }
                
                /* 力矩控制：在OPERATION_ENABLED状态下设置目标力矩 */
                if (motors[i].cia402_state == STATE_OPERATION_ENABLED && motor_enabled_safe[i]) {
                    /* 确定该电机的固定持续力矩 */
                    int16_t target_torque = 0;
                    switch (slave_idx) {
                        case 1:
                            target_torque = TORQUE_MOTOR1;  // 电机1: 20
                            break;
                        case 2:
                            target_torque = TORQUE_MOTOR2;  // 电机2: 30
                            break;
                        case 3:
                            target_torque = TORQUE_MOTOR3;  // 电机3: 70
                            break;
                        default:
                            target_torque = 0;
                            break;
                    }
                    
                    /* 检查位置限制 - 每个电机独立检查 */
                    int32_t pos = motors[i].actual_position;
                    
                    /* 如果该电机尚未停止，检查是否到达位置限制 */
                    if (!motor_stopped[slave_idx]) {
                        /* 如果达到正方向限制且力矩为正，停止该电机 */
                        if (pos >= POSITION_LIMIT_POSITIVE && target_torque > 0) {
                            target_torque = 0;
                            motor_stopped[slave_idx] = 1;
                            printf("[%.1fs] 电机%d到达上限（位置=%d），已停止\n", 
                                   time, motors[i].slave_num, pos);
                        }
                        /* 如果达到负方向限制且力矩为负，停止该电机 */
                        else if (pos <= POSITION_LIMIT_NEGATIVE && target_torque < 0) {
                            target_torque = 0;
                            motor_stopped[slave_idx] = 1;
                            printf("[%.1fs] 电机%d到达下限（位置=%d），已停止\n", 
                                   time, motors[i].slave_num, pos);
                        }
                    } else {
                        /* 电机已停止，力矩设为0 */
                        target_torque = 0;
                    }
                    
                    /* 通过PDO设置目标力矩 */
                    set_target_torque_pdo(&motors[i], target_torque);
                    
                    /* 保持控制字 */
                    write_u16(motors[i].outputs, motors[i].offset_control_word, CW_ENABLE_OPERATION);
                }
            }
            
            /* 每2.5秒输出一次状态 */
            if (cycle_count % 5000 == 0) {
                printf("\n[%.1fs] ", time);
                for (int i = 0; i < motor_count; i++) {
                    int slave_idx = motors[i].slave_num;
                    int32_t pos = motors[i].actual_position;
                    int16_t torque = motors[i].target_torque;
                    int16_t actual_torque = motors[i].actual_torque;
                    
                    /* 检查位置是否在限制范围内 */
                    const char *limit_warn = "";
                    const char *status = "";
                    if (motor_stopped[slave_idx]) {
                        status = "[已停止]";
                    }
                    if (pos >= POSITION_LIMIT_POSITIVE) {
                        limit_warn = "[上限]";
                    } else if (pos <= POSITION_LIMIT_NEGATIVE) {
                        limit_warn = "[下限]";
                    }
                    
                    printf("M%d:位置=%d%s%s 力矩=%d/%d  ", 
                           motors[i].slave_num,
                           pos,
                           limit_warn,
                           status,
                           actual_torque,
                           torque);
                }
                printf("\n");
                fflush(stdout);
            }
            
            time += CYCLE_TIME_US / 1000000.0;
        }
        
        if (!stop_program) {
            usleep(CYCLE_TIME_US);
        }
    }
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
    printf("SOEM SEA 三电机自动循环正反转控制\n");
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

