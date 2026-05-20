#ifndef SOEM_CIA_402
#define SOEM_CIA_402

/* cia402_axis_group.c
 *
 * 简化的 CiA-402 Axis 对象 + AxisGroup 管理（基于 SOEM）
 *
 * 使用示例见 main()：扫描 slaves -> map PDO -> 创建 Axis 对象 -> 组操作 -> 循环控制
 *
 * 说明：
 *  - 代码假定 SOEM 已经链接并且 ecx_config_map_group 已经执行过（IOmap 已经映射）。
 *  - 你必须根据实际从站的 PDO mapping 修改 offsets（见 Axis->in_offset/out_offset 字段）。
 *
 * 编译示例（假设 soem 在系统中）:
 * gcc -o cia402_axis_group cia402_axis_group.c -lsoem -lm
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <stdint.h>
#include <math.h>
#include "soem/soem.h"

#include "soem_utlity.h"

/* timeout 常量，和你的主程序保持一致 */
#ifndef EC_TIMEOUTRXM
#define EC_TIMEOUTRXM 500
#endif



/* ========================= 数据结构 ========================= */

/* 常用 CiA-402 模式枚举（只列举常用） */
typedef enum {
    CIA402_MODE_DEFAULT = 0,
    CIA402_MODE_PROFILE_POSITION = 1,
    CIA402_MODE_VELOCITY = 3,
    CIA402_MODE_PROFILE_VELOCITY = 3,
    CIA402_MODE_TORQUE = 10,
    CIA402_MODE_CSP = 8, /* Cyclic Synchronous Position */
    CIA402_MODE_CSV = 9, /* Cyclic Synchronous Velocity */
    CIA402_MODE_CST = 10 /* Cyclic Synchronous Torque */
} cia402_mode_t;

/* 单轴对象 */
typedef struct {
    ecx_contextt *ctx;     /* SOEM 上下文指针（共享） */
    int slave;             /* 在 ctx.slavelist 中的索引（1..slavecount） */

    /* PDO 偏移（以字节为单位，针对 ctx.slavelist[slave].inputs/outputs） */
    int in_pos_offset;     /* 输入区：实际位置 (S32) */
    int in_status_offset;  /* 输入区：状态字 (U16) */

    int out_target_pos_offset; /* 输出区：目标位置 (S32) */
    int out_control_offset;    /* 输出区：control word (U16) */
    int out_mode_offset;       /* 输出区：mode of operation (S8) or mode of operation display (S8) */


    /* 辅助状态缓存（可选） */
    int32_t actual_position;
    int32_t target_position;
    uint16_t status_word;
    uint16_t control_word;

    /* 标志 */
    int enabled;            /* 轴是否已经执行过 enable（启用） */
} cia402_axis_t;

/* AxisGroup：一组轴 */
typedef struct {
    ecx_contextt *ctx;
    cia402_axis_t **axes;
    int count;
} axis_group_t;

/* ========================= 辅助函数 ========================= */

/* pdo_config.c
 * 依赖 SOEM 的 ecx_ SDO 接口（ecx_SDOread / ecx_SDOwrite）
 */



/* 创建一个 axis 对象（使用默认偏移），如果你知道具体偏移可以覆盖这些字段 */
cia402_axis_t *cia402_axis_create(ecx_contextt *ctx, int slave)
{
    cia402_axis_t *a = (cia402_axis_t *)calloc(1, sizeof(cia402_axis_t));
    if (!a) return NULL;
    a->ctx = ctx;
    a->slave = slave;

    /* 默认偏移（和你示例一致的假定）：
       Inputs:  pos(S32) @ offset 0, status(U16) @ offset 4
       Outputs: target_pos(S32) @ offset 0, control_word(U16) @ offset 2, mode(S8) @ offset 6
       这些值仅为常见情况，实际设备可能不同 -> 可在创建后修改字段 */

    a->out_target_pos_offset = 3;
    a->out_mode_offset = 2;
    a->out_control_offset = 0;

    a->in_pos_offset = 3;
    a->in_status_offset = 0;

    a->enabled = 0;
    return a;
}
int test_basic_sdo_communication(ecx_contextt *ctx, uint16_t slave_number) {
    int ret;
    int data_size = sizeof(uint32_t); // 0x1000对象通常是32位
    uint32_t device_type_value = 0; // 用于存储读取到的设备类型值

    // 使用ecx_SDOread尝试读取从站的设备类型(0x1000, 0x00)
    ret = ecx_SDOread(ctx, slave_number, 0x1000, 0x00, FALSE, &data_size, &device_type_value, EC_TIMEOUTRXM);
    //ret = ecx_SDOread(ctx, slave_number, 0x1018, 0x02, FALSE, &data_size, &device_type_value, EC_TIMEOUTRXM);
    
    if (ret > 0) {
        // 读取成功，打印获取到的设备类型值（注意字节序转换）
        uint32_t device_type = etohl(device_type_value);
        printf("【成功】与从站 %d 的基本SDO通信正常。设备类型: 0x%08X (%u)\n", 
               slave_number, device_type, device_type);
        if (device_type == 0) {
            printf("  [警告] 设备类型为0，可能是读取错误或设备确实返回0\n");
        }
        return 0;
    } else {
        // 读取失败，根据ret或全局变量可进一步判断错误类型
        printf("【失败】无法从从站 %d 读取设备类型 (0x1000)。SDO读取返回值: %d\n", slave_number, ret);
        if (ctx->ecaterror) {
            printf("  [错误] EtherCAT错误: %s\n", ecx_elist2string(ctx));
        }
        return -1;
    }
}
void configureDriverPDO(ecx_contextt *ctx)
{
    // === Step 1: 切换到 PRE-OP ===
    // ctx->slavelist[0].state = EC_STATE_PRE_OP;
    // ecx_writestate(ctx, 0);
    int ret,ret_1;
    // if(ret==0)
    // {
    //     printf("state check time out \n");
    //     return;
    // }

    // === EtherCAT 状态说明 ===
    // PRE_OP (0x02): 预操作状态
    //   - 可以修改 PDO mapping 和 assignment（写操作）
    // SAFE_OP (0x04): 安全操作状态  
    //   - PDO 数据交换已激活，但处于安全模式
    //   - 邮箱通信通常更稳定，适合读取操作
    //   - 通常不允许修改 PDO mapping（某些从站可能允许）
    // OP (0x08): 操作状态
    //   - 完全操作状态，PDO 数据交换正常
    //   - 不允许修改 PDO mapping
    //
    // 重要：调用此函数时，从站应该已经在 SAFE_OP 状态（由 ecx_config_map_group 自动切换）
    // 参考 slaveinfo.c：它在 ecx_config_map_group 后等待 SAFE_OP，然后读取 SDO
    
    // Step 1: 验证从站当前状态（应该已经在 SAFE_OP）
    ecx_readstate(ctx);
    printf(">>> step 1 当前从站状态检查...\n");
    for (int i = 1; i <= ctx->slavecount; i++) {
        printf("从站 %d 当前状态: 0x%02X", i, ctx->slavelist[i].state);
        if (ctx->slavelist[i].state == EC_STATE_SAFE_OP) {
            printf(" (SAFE_OP) ✓\n");
        } else if (ctx->slavelist[i].state == EC_STATE_PRE_OP) {
            printf(" (PRE_OP)\n");
        } else {
            printf("\n");
        }
    }
    
    // Step 2: 在 SAFE_OP 状态下测试 SDO 通信（如果从站已经在 SAFE_OP）
    printf(">>> Step 2: 在 SAFE_OP 状态下测试 SDO 通信...\n");
    for (uint16_t i = 1; i <= ctx->slavecount; i++) {
        // 如果从站不在 SAFE_OP，先切换到 SAFE_OP
        if (ctx->slavelist[i].state != EC_STATE_SAFE_OP) {
            printf("从站 %d 不在 SAFE_OP，切换到 SAFE_OP...\n", i);
            ctx->slavelist[i].state = EC_STATE_SAFE_OP;
            ecx_writestate(ctx, i);
            ecx_statecheck(ctx, i, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);
            usleep(100000);
        }
        
        printf("从站 %d: 在 SAFE_OP 状态下测试基本 SDO 通信...\n", i);
        if (test_basic_sdo_communication(ctx, i) == 0) {
            printf("从站 %d: SAFE_OP 状态下通信正常\n", i);
            // 尝试读取 PDO assignment 验证
            uint32_t *test_entries = NULL;
            int test_count = 0;
            int test_ret = read_pdo_assignments(ctx, i, ECT_SDO_RXPDOASSIGN, &test_entries, &test_count);
            if (test_ret == 0) {
                printf("从站 %d: 成功读取 0x1C12，当前有 %d 个条目\n", i, test_count);
                if (test_entries) free(test_entries);
            } else {
                printf("从站 %d: 读取 0x1C12 失败 (ret=%d)，但基本通信正常\n", i, test_ret);
            }
        } else {
            printf("从站 %d: SAFE_OP 状态下通信失败\n", i);
        }
    }
    
    // Step 3: 切换到 PRE_OP 状态进行修改
    printf(">>> Step 3: 切换到 PRE_OP 状态进行 PDO 配置...\n");
    for (int slave = 1; slave <= ctx->slavecount; slave++) {
        ctx->slavelist[slave].state = EC_STATE_PRE_OP;
        ecx_writestate(ctx, slave);
        ret=ecx_statecheck(ctx, slave, EC_STATE_PRE_OP, EC_TIMEOUTSTATE);
        printf("slave %d 号状态为：%d\n",slave,ret);
    }
    // 等待所有从站进入 PRE-OP 状态
    int all_pre_op = 0;
    int chk = 50;
    while (chk-- && !all_pre_op) {
        all_pre_op = 1;
        ecx_statecheck(ctx, 0, EC_STATE_PRE_OP, 50000);
        for (int slave = 1; slave <= ctx->slavecount; slave++) {
            if (ctx->slavelist[slave].state != EC_STATE_PRE_OP) {
                all_pre_op = 0;
                break;
            }
        }
        usleep(10000);
    }
    if (!all_pre_op) {
        printf("错误：并非所有从站都进入 PRE-OP 状态！\n");
        return;
    }
    else
    {
        printf(">>> 已切换到 PRE-OP 状态，开始配置 PDO...\n");
    }
    // // ===定义 PDO 映射内容 ===
    uint32_t rx_entries[] = {
        make_map_entry(0x6040, 0x00, 16), // ControlWord
        make_map_entry(0x6060, 0x00, 8),  // ModeOfOperation
        make_map_entry(0x607A, 0x00, 32)  // Target Position
    };


    uint32_t tx_entries[] = {
        make_map_entry(0x6041, 0x00, 16), // Status word
        make_map_entry(0x6061, 0x00, 8), //mod of
        make_map_entry(0x6064, 0x00, 32)  // Actual position
    };
    uint32_t *entries ;    // 输出条目数组
    int entry_count = 0;          // 输出条目数量

    // === 在 PRE_OP 状态下清空并配置 PDO Assignment 和 Mapping ===
    int ret2;
    for (uint16_t i = 1; i <=ctx->slavecount; i++) {
        // 强制刷新从站状态
        ecx_readstate(ctx);
        
        
        // === Step 3.1: 先清空 PDO Assignment (0x1C12 和 0x1C13) ===
        // 这是修改 PDO mapping 的前提条件
        // 注意：某些从站可能不允许完全清空 TxPDO Assignment，这是正常的
        printf("\n>>> 从站 %d: 开始清空 PDO Assignment...\n", i);
        int ret_clear_rx = clear_pdo_assignments(ctx, i, ECT_SDO_RXPDOASSIGN);
        if (ret_clear_rx == 0) {
            printf("从站 %d: 0x1C12 (RxPDO Assignment) 清空成功。\n", i);
        } else {
            printf("从站 %d: 0x1C12 (RxPDO Assignment) 清空失败或部分失败！ret=%d\n", i, ret_clear_rx);
        }
        
        int ret_clear_tx = clear_pdo_assignments(ctx, i, ECT_SDO_TXPDOASSIGN);
        if (ret_clear_tx == 0) {
            printf("从站 %d: 0x1C13 (TxPDO Assignment) 清空成功。\n", i);
        } else {
            printf("从站 %d: 0x1C13 (TxPDO Assignment) 清空失败或部分失败！ret=%d\n", i, ret_clear_tx);
            printf("  注意：某些从站（特别是CiA-402驱动器）可能不允许完全清空TxPDO Assignment。\n");
            printf("  如果后续PDO mapping配置成功，可以忽略此警告。\n");
        }
        

        
        // === Step 3.3: 写 0x1600 (RxPDO 映射内容) ===
        ret2=write_pdo_mapping(ctx, i, 0x1600, rx_entries, sizeof(rx_entries)/sizeof(rx_entries[0]));
        if ( ret2== 0)
            printf("从站 %d: 0x1600 RxPDO 映射配置成功。\n",i);
        else
            printf("从站 %d: 0x1600 RxPDO 映射配置失败！ret2=%d\n",i,ret2);

        // === Step 3.4: 写 0x1A00 (TxPDO 映射内容) ===
        ret2=write_pdo_mapping(ctx, i, 0x1A00, tx_entries, sizeof(tx_entries)/sizeof(tx_entries[0]));
        if (ret2 == 0)
            printf("从站 %d: 0x1A00 TxPDO 映射配置成功。\n",i);
        else
            printf("从站 %d: 0x1A00 TxPDO 映射配置失败！ret2=%d\n",i,ret2);
    }

    
        


    // === Step 5: 配置 PDO Assignment ===
    uint32_t rxpdo_list[] = { 0x1600 };
    uint32_t txpdo_list[] = { 0x1A00 };

    for (uint16_t i = 1; i <=ctx->slavecount; i++) 
    {
        if (write_pdo_assignments(ctx, i, 0x1C12, rxpdo_list,1) == 0)
            printf("axis:%d,0x1C12 (RxPDO) 分配成功。\n",i);
        else
            printf("axis:%d,0x1C12 (RxPDO) 分配失败！\n",i);

        if (write_pdo_assignments(ctx, i, 0x1C13, txpdo_list,1) == 0)
            printf("axis:%d,0x1C13 (TxPDO) 分配成功。\n",i);
        else
            printf("axis:%d,0x1C13 (TxPDO) 分配失败！\n",i);
    }



    // === Step 6: 打印配置结果 ===
    printf("\n>>> 当前 PDO 分配状态:\n");
    uint32_t *rx_pdos = NULL, *tx_pdos = NULL;
    int rx_cnt = 0, tx_cnt = 0;
    int ret7,ret8;
    for (uint16_t i = 1; i <=ctx->slavecount; i++) 
    {
        printf("++++++++++++++++++++++++++++++++++++++++++++++++++\n");
            ret7=read_pdo_assignments(ctx, i, ECT_SDO_RXPDOASSIGN, &rx_pdos, &rx_cnt);
            if (ret7 == 0)
            {
                //print_pdo_assignments(i,rx_pdos, rx_cnt, "0x1C12 (RxPDO)");
                printf("rx_pdos 0x%p, rx_cnt %d\n", (void *)rx_pdos, rx_cnt);
            }
            else
            {
                printf("ret7:%d\n",ret7);
            }
                
            ret8=read_pdo_assignments(ctx, i, ECT_SDO_TXPDOASSIGN, &tx_pdos, &tx_cnt) ;
            if (ret8== 0)
            {
                printf("tx_pdos 0x%p, tx_cnt %d\n", (void *)tx_pdos, tx_cnt);
                //print_pdo_assignments(i,tx_pdos, tx_cnt, "0x1C13 (TxPDO)");
            }
            else
            {
                printf("ret8 %d\n",ret8);
            }

            printf("\n>>> axis:%d,PDO Offset 分析：\n",i);
            for (int ii = 0; ii < rx_cnt; ++ii)
            {
                uint16_t idx = (rx_pdos[ii] >> 16) & 0xFFFF;
                uint32_t *entries = NULL;
                int cnt = 0;
                if (read_pdo_mapping(ctx, i, idx, &entries, &cnt) == 0)
                {
                    char label[32];
                    sprintf(label, "axis:%d,RxPDO 0x%04X", i,idx);
                    print_pdo_offsets(entries, cnt, label);
                    free(entries);
                }
            }

            for (int ii = 0; ii < tx_cnt; ++ii)
            {
                uint16_t idx = (tx_pdos[ii] >> 16) & 0xFFFF;
                uint32_t *entries = NULL;
                int cnt = 0;
                if (read_pdo_mapping(ctx, i, idx, &entries, &cnt) == 0)
                {
                    char label[32];
                    sprintf(label, "axis:%d,TxPDO 0x%04X", i, idx);
                    print_pdo_offsets(entries, cnt, label);
                    free(entries);
                }
            }
    }


    printf(">>> PDO 配置完成，可切换到 SAFE-OP / OP 模式。\n");
}
/* 简单循环示例：读取每个轴 actual position，向其写 target position（正弦）*/


/* 销毁 axis 对象 */
void cia402_axis_destroy(cia402_axis_t *a)
{
    if (!a) return;
    free(a);
}

/* 创建 group（浅拷贝 axis 指针数组） */
axis_group_t *axis_group_create(ecx_contextt *ctx, cia402_axis_t **axes, int count)
{
    axis_group_t *g = (axis_group_t *)calloc(1, sizeof(axis_group_t));
    if (!g) return NULL;
    g->ctx = ctx;
    g->axes = (cia402_axis_t **)calloc(count, sizeof(cia402_axis_t *));
    for (int i = 0; i < count; ++i) g->axes[i] = axes[i];
    g->count = count;
    return g;
}

void axis_group_destroy(axis_group_t *g)
{
    if (!g) return;
    free(g->axes);
    free(g);
}

/* 读取单轴的输入 PDO（根据偏移） */
void cia402_axis_update_input(cia402_axis_t *a)
{
    if (!a || !a->ctx) return;
    uint8_t *inputs = a->ctx->slavelist[a->slave].inputs;
    if (!inputs) return;

    /* 注意边界检查在真实代码中应更严格（检查输入缓冲区大小） */
    if (a->in_pos_offset >= 0)
        a->actual_position = EC_READ_S32(inputs + a->in_pos_offset);
    if (a->in_status_offset >= 0)
        a->status_word = EC_READ_U16(inputs + a->in_status_offset);
}

/* 写输出 PDO（立即写入 ctx.slavelist[].outputs）——这里只是修改 outputs 缓冲区，真正发送在 cyclic loop 调用 ecx_send_processdata */
void cia402_axis_write_target_position(cia402_axis_t *a, int32_t target_pos)
{
    if (!a || !a->ctx) return;
    uint8_t *outputs = a->ctx->slavelist[a->slave].outputs;
    if (!outputs) return;
    if (a->out_target_pos_offset >= 0) {
        EC_WRITE_S32(outputs + a->out_target_pos_offset, target_pos);
        a->target_position = target_pos;
    }
}

/* 写控制字（U16） */
void cia402_axis_write_control_word(cia402_axis_t *a, uint16_t cw)
{
    if (!a || !a->ctx) return;
    uint8_t *outputs = a->ctx->slavelist[a->slave].outputs;
    if (!outputs) return;
    if (a->out_control_offset >= 0) {
        EC_WRITE_U16(outputs + a->out_control_offset, cw);
        a->control_word = cw;
    }
}

/* 写模式（mode of operation，S8 或 U8） */
void cia402_axis_write_mode(cia402_axis_t *a, int8_t mode)
{
    if (!a || !a->ctx) return;
    uint8_t *outputs = a->ctx->slavelist[a->slave].outputs;
    if (!outputs) return;
    if (a->out_mode_offset >= 0) {
        EC_WRITE_U8(outputs + a->out_mode_offset, (uint8_t)mode);
    }
}

/* 读取状态字并判断是否处于某个 CiA-402 子状态（常见位掩码） */
int cia402_axis_is_ready_to_switch_on(cia402_axis_t *a)
{
    /* 例如检查 (status & 0x006F) == 0x0040 等；这只是示例 */
    return ( (a->status_word & 0x004F) == 0x0040 );
}

/* 执行标准上电（enable）序列（简化版）：
   1) 从状态判断，发送 control_word = 0x0006 (Shutdown -> ReadyToSwitchOn)
   2) control_word = 0x0007 (Switch On)
   3) control_word = 0x000F (Enable Operation)
   以上只是常见序列，真实设备可能需要更多 step/检测ACK
*/
void cia402_axis_power_on(cia402_axis_t *a)
{
    if (!a) return;
    /* 简化：直接写 enable 操作（可替换为逐步状态机） */
    cia402_axis_write_control_word(a, 0x0006); /* Ready to switch on */
    /* 等待/在循环中实际发送后会在下一个周期生效 */
    cia402_axis_write_control_word(a, 0x0007); /* Switched on */
    cia402_axis_write_control_word(a, 0x000F); /* Enable operation */
    a->enabled = 1;//这里应该检测是否power on成功
}

/* 下电（简单） */
void cia402_axis_power_off(cia402_axis_t *a)
{
    if (!a) return;
    cia402_axis_write_control_word(a, 0x0000);
    a->enabled = 0;
}

/* 设置模式（例如 CSP/CSV/CST/PP 等） */
void cia402_axis_set_mode(cia402_axis_t *a, cia402_mode_t mode)
{
    cia402_axis_write_mode(a, (int8_t)mode);
}

/* ========================= 组操作（对多个轴并行） ========================= */

void axis_group_power_on(axis_group_t *g)
{
    if (!g) return;
    for (int i = 0; i < g->count; ++i) {
        cia402_axis_power_on(g->axes[i]);
    }
}

void axis_group_power_off(axis_group_t *g)
{
    if (!g) return;
    for (int i = 0; i < g->count; ++i) {
        cia402_axis_power_off(g->axes[i]);
    }
}

void axis_group_set_mode(axis_group_t *g, cia402_mode_t mode)
{
    if (!g) return;
    for (int i = 0; i < g->count; ++i) {
        cia402_axis_set_mode(g->axes[i], mode);
    }
}

/* 读取所有轴的输入（刷新缓存） */
void axis_group_update_inputs(axis_group_t *g)
{
    if (!g) return;
    for (int i = 0; i < g->count; ++i)
        cia402_axis_update_input(g->axes[i]);
}

/* 给组中每个轴写同样的目标位置（便于示例） */
void axis_group_set_target_positions(axis_group_t *g, int32_t *positions)
{
    if (!g) return;
    for (int i = 0; i < g->count; ++i) {
        cia402_axis_write_target_position(g->axes[i], positions[i]);
    }
}





#endif