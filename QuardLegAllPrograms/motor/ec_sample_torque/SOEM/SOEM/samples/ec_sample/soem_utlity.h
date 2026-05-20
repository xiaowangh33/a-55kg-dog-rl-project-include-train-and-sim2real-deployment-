#ifndef SOEM_UTLITY
#define SOEM_UTLITY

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


/* 兼容 EC_READ/WRITE 宏（如果 SOEM 版本没有） */
#ifndef EC_READ_S32
#include <endian.h>
#define EC_READ_S8(ptr)  (*(int8_t *)(ptr))
#define EC_READ_U8(ptr)  (*(uint8_t *)(ptr))
#define EC_READ_S16(ptr) ((int16_t)le16toh(*(uint16_t *)(ptr)))
#define EC_READ_U16(ptr) ((uint16_t)le16toh(*(uint16_t *)(ptr)))
#define EC_READ_S32(ptr) ((int32_t)le32toh(*(uint32_t *)(ptr)))
#define EC_READ_U32(ptr) ((uint32_t)le32toh(*(uint32_t *)(ptr)))
#define EC_WRITE_S8(ptr,val)  (*(int8_t *)(ptr) = (int8_t)(val))
#define EC_WRITE_U8(ptr,val)  (*(uint8_t *)(ptr) = (uint8_t)(val))
#define EC_WRITE_S16(ptr,val) (*(uint16_t *)(ptr) = htole16((int16_t)(val)))
#define EC_WRITE_U16(ptr,val) (*(uint16_t *)(ptr) = htole16((uint16_t)(val)))
#define EC_WRITE_S32(ptr,val) (*(uint32_t *)(ptr) = htole32((int32_t)(val)))
#define EC_WRITE_U32(ptr,val) (*(uint32_t *)(ptr) = htole32((uint32_t)(val)))
#endif

/* 读取 PDO assignment（如 0x1C12 / 0x1C13），返回动态分配的 uint32_t 数组（caller 负责 free） */
/* 返回 0 表示成功，非 0 表示失败 */
int read_pdo_assignments(ecx_contextt *ctx, uint16_t slave, uint16_t assign_index,
                         uint32_t **out_entries, int *out_count)
{
    if (!ctx || !out_entries || !out_count) {
        printf("  [错误] read_pdo_assignments: 无效参数\n");
        return -1;
    }
    
    // 检查从站状态
    if (slave > ctx->slavecount) {
        printf("  [错误] 从站 %d 超出范围（最大：%d）\n", slave, ctx->slavecount);
        return -1;
    }
    
    // 检查从站是否支持 CoE
    if (!(ctx->slavelist[slave].mbx_proto & ECT_MBXPROT_COE)) {
        printf("  [错误] 从站 %d 不支持 CoE (CAN over EtherCAT)\n", slave);
        return -1;
    }
    
    // 检查从站状态
    uint16_t current_state = ctx->slavelist[slave].state;
    if (current_state != EC_STATE_PRE_OP && current_state != EC_STATE_SAFE_OP) {
        printf("  [警告] 从站 %d 当前状态为 0x%02X，建议在 PRE-OP 或 SAFE-OP 状态下操作\n", 
               slave, current_state);
    }
    
    int ret;
    int psize;
    uint8_t sub0 = 0;
    /* 先读取 subindex0（条目数） */
    psize = 1; /* subindex0 is size 1 (uint8) usually */
    uint8_t count8 = 0;
    printf("  [调试] 从站 %d: 尝试读取 0x%04X:00 (1字节)...\n", slave, assign_index);
    ret = ecx_SDOread(ctx, slave, assign_index, 0x00, FALSE, &psize, &count8, EC_TIMEOUTRXM);
    if (ret <= 0) {
        printf("  [调试] 1字节读取失败 (wkc=%d)，尝试4字节...\n", ret);
        /* 有些实现 subindex0 为 uint16 或者不可读 -> 尝试读 2/4 bytes */
        psize = 4;
        uint32_t count32 = 0;
        ret = ecx_SDOread(ctx, slave, assign_index, 0x00, FALSE, &psize, &count32, EC_TIMEOUTRXM);
        if (ret <= 0) {
            printf("  [错误] 从站 %d: 无法读取 0x%04X:00 (wkc=%d)\n", slave, assign_index, ret);
            printf("  [诊断] 可能原因：1) 从站不在PRE-OP状态 2) 从站不支持该对象 3) SDO通信失败\n");
            return -2; /* 无法读取 subindex0 */
        }
        count8 = (uint8_t)count32;
    }
    int count = (int)count8;
    printf("  [调试] 从站 %d: 0x%04X 有 %d 个条目\n", slave, assign_index, count);
    
    if (count <= 0) {
        *out_entries = NULL;
        *out_count = 0;
        return 0;
    }

    uint32_t *entries = (uint32_t *)calloc(count, sizeof(uint32_t));
    if (!entries) {
        printf("  [错误] 内存分配失败\n");
        return -3;
    }

    for (int i = 0; i < count; i++) {
        int sub = i + 1;
        psize = 4;
        uint32_t map = 0;
        ret = ecx_SDOread(ctx, slave, assign_index, sub, FALSE, &psize, &map, EC_TIMEOUTRXM);
        if (ret <= 0) {
            printf("  [错误] 从站 %d: 读取 0x%04X:%02d 失败 (wkc=%d)\n", slave, assign_index, sub, ret);
            free(entries);
            return -4; /* 读取条目失败 */
        }
        entries[i] = map;
    }
    *out_entries = entries;
    *out_count = count;
    return 0;
}

/* 打印 assignment 的内容（可读的 index:sub:bitlen） */
void print_pdo_assignments(uint16_t slave,uint32_t *entries, int count, const char *label)
{
    printf("axis:%d,PDO Assign %s: count=%d\n",slave, label, count);
    for (int i = 0; i < count; i++) {
        uint32_t m = entries[i];
        uint16_t idx = (uint16_t)((m >> 16) & 0xFFFF);
        uint8_t sub = (uint8_t)((m >> 8) & 0xFF);
        uint8_t bits = (uint8_t)(m & 0xFF);
        printf("  [%d] 0x%04X:%02X (%3u bits)  raw=0x%08X\n", i+1, idx, sub, bits, m);
    }
}

/* 读取某个 PDO 映射（比如 index=0x1600/0x1A00），返回 entries（32-bit mapping） */
int read_pdo_mapping(ecx_contextt *ctx, uint16_t slave, uint16_t pdo_index,
                     uint32_t **out_entries, int *out_count)
{
    return read_pdo_assignments(ctx, slave, pdo_index, out_entries, out_count);
}

/* 计算并打印某个 PDO 中所有条目的 byte/bit offset（从 PDO 起始位置算起） */
void print_pdo_offsets(uint32_t *pdo_entries, int pdo_count, const char *pdo_name)
{
    if (!pdo_entries || pdo_count <= 0) {
        printf("%s: empty\n", pdo_name);
        return;
    }
    unsigned int bitpos = 0;
    printf("Offsets for %s:\n", pdo_name);
    for (int i = 0; i < pdo_count; i++) {
        uint32_t m = pdo_entries[i];
        uint16_t idx = (m >> 16) & 0xFFFF;
        uint8_t sub = (m >> 8) & 0xFF;
        uint8_t bits = m & 0xFF;
        unsigned int byte_offset = bitpos / 8;
        unsigned int bit_offset = bitpos % 8;
        printf("  Entry %d : 0x%04X:%02X  bits=%u  -> byte_offset=%u bit_offset=%u\n",
               i+1, idx, sub, bits, byte_offset, bit_offset);
        bitpos += bits;
    }
    printf("  Total bits = %u, total bytes (rounded up) = %u\n", bitpos, (bitpos + 7) / 8);
}


int write_pdo_mapping(ecx_contextt *ctx, uint16_t slave, uint16_t index, uint32_t *entries, int n_entries)
{
    int wkc;
    uint8_t subidx;
    uint8_t n;
    uint32_t n32;

    printf("配置 PDO 映射 0x%04X，共 %d 项...\n", index, n_entries);

    // === Step 1: 清空当前映射 ===
    subidx = 0;
    n = 0;
    wkc = ecx_SDOwrite(ctx, slave, index, subidx, FALSE, sizeof(n), &n, EC_TIMEOUTSAFE);
    if (wkc <= 0)
    {
        n32 = 0;
        wkc = ecx_SDOwrite(ctx, slave, index, subidx, FALSE, sizeof(n32), &n32, EC_TIMEOUTSAFE);
        if (wkc <= 0)
        {
        printf("清空 0x%04X 映射失败！(wkc=%d)\n", index, wkc);
        return -1;
        }

    }

    // === Step 2: 逐项写入每个 entry ===
    for (int i = 0; i < n_entries; i++)
    {
        subidx = i + 1;
        uint32_t val = entries[i];
        wkc = ecx_SDOwrite(ctx, slave, index, subidx, FALSE, sizeof(val), &val, EC_TIMEOUTSAFE);
        if (wkc <= 0)
        {
            printf("写入 0x%04X 子索引 %d 失败 (wkc=%d)\n", index, subidx, wkc);
            return -2;
        }
    }

    // === Step 3: 写回条目数 ===
    subidx = 0;
    n = n_entries;
    wkc = ecx_SDOwrite(ctx, slave, index, subidx, FALSE, sizeof(n), &n, EC_TIMEOUTSAFE);
    if (wkc <= 0)
    {
        n32 = n_entries;
        wkc = ecx_SDOwrite(ctx, slave, index, subidx, FALSE, sizeof(n32), &n32, EC_TIMEOUTSAFE);
        if (wkc <= 0)
        {
            printf("写入 0x%04X 子索引0失败！(wkc=%d)\n", index, wkc);
            return -3;
        }

    }

    // === Step 4: 验证读取 ===

        /* 先读取 subindex0（条目数） */
    int ret;
    int psize;
    psize = 1; /* subindex0 is size 1 (uint8) usually */
    uint8_t count8 = 0;
    ret = ecx_SDOread(ctx, slave, index, 0x00, FALSE, &psize, &count8, EC_TIMEOUTRXM);

    printf("✅ 0x%04X 映射完成，共 %d 项。(wkc:%d)\n", index, count8,ret);

    // uint8_t read_buf = 0;
    // n32 = 0;
    // wkc = ecx_SDOread(ctx, slave, index, 0x00, FALSE, &n32, &read_buf, EC_TIMEOUTSAFE);
    // if (wkc > 0)
    //     printf("✅ 0x%04X 映射完成，共 %d 项。(wkc:%d)\n", index, read_buf,wkc);
    // else
    //     printf("⚠️ 0x%04X 映射完成，但校验失败。(wkc:%d)\n", index,wkc);

    return 0;
}

/* 清空 PDO Assignment（更健壮的方法：先读取再逐个删除） */
int clear_pdo_assignments(ecx_contextt *ctx, uint16_t slave, uint16_t assign_index)
{
    if (!ctx) {
        printf("  [错误] clear_pdo_assignments: ctx 为空\n");
        return -1;
    }
    
    // 检查从站状态
    if (slave > ctx->slavecount) {
        printf("  [错误] 从站 %d 超出范围（最大：%d）\n", slave, ctx->slavecount);
        return -1;
    }
    
    // 检查从站状态
    uint16_t current_state = ctx->slavelist[slave].state;
    printf("  [调试] 从站 %d 当前状态: 0x%02X", slave, current_state);
    if (current_state == EC_STATE_PRE_OP) {
        printf(" (PRE-OP) ✓\n");
    } else if (current_state == EC_STATE_SAFE_OP) {
        printf(" (SAFE-OP) ⚠\n");
    } else {
        printf(" ⚠⚠⚠ 建议切换到 PRE-OP 状态\n");
    }
    
    int ret;
    int psize;
    uint32_t *existing_entries = NULL;
    int existing_count = 0;
    
    /* 1) 先读取当前的 assignment 条目 */
    printf("  [步骤1] 读取当前 PDO Assignment 条目...\n");
    ret = read_pdo_assignments(ctx, slave, assign_index, &existing_entries, &existing_count);
    if (ret != 0) {
        printf("  [警告] 无法读取 0x%04X 当前条目 (ret=%d)，尝试直接清空...\n", assign_index, ret);
        existing_count = 0;
    } else {
        printf("  [信息] 从站 %d: 0x%04X 当前有 %d 个条目\n", slave, assign_index, existing_count);
    }
    
    /* 2) 如果存在条目，先逐个删除（写0到每个subindex） */
    if (existing_count > 0) {
        printf("  [步骤2] 逐个删除条目（从后往前）...\n");
        uint32_t zero = 0;
        psize = 4;
        for (int i = existing_count; i >= 1; i--) {  // 从后往前删除
            printf("  [调试] 尝试删除子索引 %d...\n", i);
            ret = ecx_SDOwrite(ctx, slave, assign_index, (uint8_t)i, FALSE, psize, &zero, EC_TIMEOUTRXM);
            if (ret > 0) {
                printf("  [成功] 从站 %d: 0x%04X 子索引 %d 删除成功\n", slave, assign_index, i);
            } else {
                printf("  [失败] 从站 %d: 0x%04X 子索引 %d 删除失败 (wkc=%d)\n", slave, assign_index, i, ret);
                printf("  [诊断] 可能原因：1) 从站不允许删除该条目 2) 从站状态不正确 3) SDO写入失败\n");
            }
            usleep(20000); // 等待20ms，让从站处理
        }
        if (existing_entries) free(existing_entries);
    }
    
    /* 3) 最后写 0 到 subindex0 清空计数 */
    printf("  [步骤3] 清空 subindex0（写0到计数）...\n");
    uint8_t zero8 = 0;
    psize = 1;
    ret = ecx_SDOwrite(ctx, slave, assign_index, 0x00, FALSE, psize, &zero8, EC_TIMEOUTRXM);
    if (ret <= 0) {
        printf("  [调试] 1字节写入失败 (wkc=%d)，尝试4字节...\n", ret);
        /* 有些设备期望 4 字节写操作 */
        uint32_t zero32 = 0;
        psize = 4;
        ret = ecx_SDOwrite(ctx, slave, assign_index, 0x00, FALSE, psize, &zero32, EC_TIMEOUTRXM);
        if (ret <= 0) {
            printf("  [错误] 从站 %d: 0x%04X subindex0 清空失败 (wkc=%d)\n", slave, assign_index, ret);
            printf("  [诊断] 可能原因：1) 从站不允许清空 2) 从站状态不正确 3) SDO写入失败\n");
            return -2; /* 无法清空 subindex0 */
        } else {
            printf("  [成功] 从站 %d: 0x%04X subindex0 清空成功（使用4字节）\n", slave, assign_index);
        }
    } else {
        printf("  [成功] 从站 %d: 0x%04X subindex0 清空成功（使用1字节）\n", slave, assign_index);
    }
    
    /* 4) 验证清空结果 */
    printf("  [步骤4] 验证清空结果...\n");
    usleep(50000); // 等待50ms，让从站处理
    uint32_t *verify_entries = NULL;
    int verify_count = 0;
    ret = read_pdo_assignments(ctx, slave, assign_index, &verify_entries, &verify_count);
    if (ret == 0 && verify_count == 0) {
        if (verify_entries) free(verify_entries);
        printf("  [成功] 从站 %d: 0x%04X 完全清空成功\n", slave, assign_index);
        return 0; // 清空成功
    } else {
        printf("  [警告] 从站 %d: 0x%04X 清空后仍有 %d 个条目", slave, assign_index, verify_count);
        if (verify_count < existing_count) {
            printf("（已减少 %d 个，部分成功）\n", existing_count - verify_count);
        } else {
            printf("（可能从站不允许清空）\n");
        }
        if (verify_entries) free(verify_entries);
        // 即使还有条目，如果数量减少了也算部分成功
        return (verify_count < existing_count) ? 0 : -3;
    }
}

int write_pdo_assignments(ecx_contextt *ctx, uint16_t slave, uint16_t assign_index,
                          uint32_t *entries, int count)
{
    if (!ctx) return -1;
    int ret;
    int psize;

    /* 1) 写 0 到 subindex0 清空 */
    uint8_t zero8 = 0;
    psize = 1;
    ret = ecx_SDOwrite(ctx, slave, assign_index, 0x00, FALSE, psize, &zero8, EC_TIMEOUTRXM);
    if (ret <= 0) {
        /* 有些设备期望 4 字节写操作 */
        uint32_t zero32 = 0;
        psize = 4;
        ret = ecx_SDOwrite(ctx, slave, assign_index, 0x00, FALSE, psize, &zero32, EC_TIMEOUTRXM);
        if (ret <= 0) {
            return -2; /* 无法清空 subindex0 */
        }
    }

    /* 2) 写每个 mapping 条目（4 bytes each） */
    for (int i = 0; i < count; i++) {
        int sub = i + 1;
        uint32_t map = entries[i];
        psize = 4;
        ret = ecx_SDOwrite(ctx, slave, assign_index, (uint8_t)sub, FALSE, psize, &map, EC_TIMEOUTRXM);
        if (ret <= 0) return -3; /* 写入某条失败 */
    }

    /* 3) 写 subindex0 = count */
    uint8_t cnt8 = (uint8_t)count;
    psize = 1;
    ret = ecx_SDOwrite(ctx, slave, assign_index, 0x00, FALSE, psize, &cnt8, EC_TIMEOUTRXM);
    if (ret <= 0) {
        uint32_t cnt32 = (uint32_t)count;
        psize = 4;
        ret = ecx_SDOwrite(ctx, slave, assign_index, 0x00, FALSE, psize, &cnt32, EC_TIMEOUTRXM);
        if (ret <= 0) return -4; /* 写入 count 失败 */
    }

    return 0;
}

/* 辅助：把 index/sub/bitlen 组合成一个 32-bit mapping entry */
inline uint32_t make_map_entry(uint16_t index, uint8_t subindex, uint8_t bitlen)
{
    return ((uint32_t)index << 16) | ((uint32_t)subindex << 8) | (uint32_t)bitlen;
}






#endif