/* soem_csp_sin_auto.c
   SOEM + CSP 多轴 sin 位置控制（自动从 PDO 映射解析偏移，并尝试通过 SDO 进入 CSP）
   编译：gcc -O2 -std=c99 -o soem_csp_sin_auto soem_csp_sin_auto.c -lrt
   运行：sudo ./soem_csp_sin_auto <ifname> <n_axis>
   说明：若某从站未映射标准对象 (0x607A/0x6064)，程序会回退到默认偏移（见 DEFAULT_*）。


   自动解析依赖：代码通过 SDO 读取 0x1C12 (RxPDO) 与 0x1C13 (TxPDO) 的映射项来查找 0x607A:00 和 0x6064:00。这假设你的设备把 Target/Actual 放在标准索引上并映射到 PDO。如果厂商改用了不同索引或 subindex，请修改 IDX_TARGET_POS/IDX_ACTUAL_POS 或直接提供设备的 ESI / OD 条目给我，我可以针对性调整。

mapping entry 格式：映射项按 CiA-402/CoE 规范为 32-bit：[index(16)] [subindex(8)] [bitlength(8)]。我用了该格式解析。若厂商 ESI 使用非标准，可能需要手动查阅 ESI。

控制字 / 状态机：我用 SDO 写 0x6060 = 8 (CSP) 并尝试写 0x6040（shutdown -> enable）；很多厂商需要在 PDO 中写 controlword（即 controlword 是 process data），或需要先解除故障（fault reset 0x80），或需要特定 SDO 初始化步骤（比如设置 interpolation time, motion profile 等）。若你能提供具体从站型号（vendor/product）或 ESI 文件，我会把初始化序列改写成厂商推荐的安全序列。

数据宽度：示例假设 32-bit 位置值。若设备使用 64-bit，请把 pos_t 改为 int64_t，并把 read_pos32/write_pos32 换成 64-bit 的 memcpy 读写。

安全测试：首次运行请把 amplitude=0 或很小，确认从站能平滑接收并进入 CSP（没有跟踪错误/tracking error）。并确保驱动在 OP 状态可接受外部 Target Position 更新。

如果解析失败：程序会打印警告并使用默认偏移（DEFAULT_*）。你也可以直接把每个从站的偏移手动填入 slave_target_offset_bytes[slave] / slave_actual_offset_bytes[slave]。
*/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <signal.h>
#include <inttypes.h>
#include <unistd.h>
#include "soem/soem.h"

#define CYCLE_NS       1000000L   /* 1 ms */
#define MAX_SLAVES     64
#define IO_MAP_SIZE    4096

static volatile int keeprunning = 1;
void sigint_handler(int sig) { (void)sig; keeprunning = 0; }

/* 默认回退偏移（字节），当自动解析失败时使用 */
#define DEFAULT_TARGET_OFFSET_BYTES  0
#define DEFAULT_ACTUAL_OFFSET_BYTES  0

/* 目标/实际对象索引/子项 */
#define IDX_TARGET_POS     0x607A
#define IDX_ACTUAL_POS     0x6064
#define SUBIDX_0           0x00

typedef int32_t pos_t; /* 如果你的设备是 int64，请改为 int64_t 并修改读写 */

/* IOmap */
static uint8_t IOmap[IO_MAP_SIZE];

/* 全局 ctx（你要求使用 static ecx_contextt ctx;） */
static ecx_contextt ctx;

/* per-slave offsets (bytes) */
static int32_t slave_target_offset_bytes[MAX_SLAVES];
static int32_t slave_actual_offset_bytes[MAX_SLAVES];

/* little-endian read/write 32bit helpers */
static inline pos_t read_pos32(uint8_t *p) {
    int32_t v;
    memcpy(&v, p, sizeof(int32_t));
    return (pos_t)v;
}
static inline void write_pos32(uint8_t *p, pos_t v) {
    int32_t vv = (int32_t)v;
    memcpy(p, &vv, sizeof(int32_t));
}

/* --- SDO helper: 读 32-bit (unsigned) 或 8/16/32 sized data --- */
static int sdo_read_u32(int slave, uint16_t index, uint8_t subindex, uint32_t *value)
{
    int ret;
    uint32_t val = 0;
    ret = ecx_SDOread(&ctx, slave, index, subindex, FALSE, &val, sizeof(val), EC_TIMEOUTRXM);
    if (ret <= 0) return -1;
    *value = val;
    return 0;
}

/* 读取 PDO mapping 列表（0x1C12 Rx / 0x1C13 Tx），解析 mapping entry */
static int discover_offsets_for_slave(int slave)
{
    /* 返回：0 成功（可能部分找到）， -1 全部失败 */
    /* 我们会解析 Rx PDOs (0x1C12) 寻找 0x607A （Target position）并计算 offset（bits）；
       解析 Tx PDOs (0x1C13) 寻找 0x6064 (Position actual) 并计算 offset（bits） */
    uint16_t rx_map_index = 0x1C12;
    uint16_t tx_map_index = 0x1C13;
    uint32_t entries = 0;
    uint32_t i;
    int found_target = 0, found_actual = 0;

    /* 初始化为默认回退 */
    slave_target_offset_bytes[slave] = DEFAULT_TARGET_OFFSET_BYTES;
    slave_actual_offset_bytes[slave] = DEFAULT_ACTUAL_OFFSET_BYTES;

    /* 首先读取 Rx count */
    if (sdo_read_u32(slave, rx_map_index, 0x00, &entries) == 0 && entries > 0) {
        /* 逐项读取 mapping entries：每项是 32-bit mapping -> (index<<16) | (subindex<<8) | bitlength */
        uint32_t bit_offset = 0;
        for (i = 1; i <= entries; ++i) {
            uint32_t map_val = 0;
            if (sdo_read_u32(slave, rx_map_index, (uint8_t)i, &map_val) != 0) {
                /* 无法读取某项，跳出 */
                break;
            }
            uint16_t idx = (uint16_t)((map_val >> 16) & 0xFFFF);
            uint8_t sub = (uint8_t)((map_val >> 8) & 0xFF);
            uint8_t bits = (uint8_t)(map_val & 0xFF);

            if (idx == IDX_TARGET_POS && sub == SUBIDX_0) {
                /* 目标项在 outputs 的当前位置 bit_offset */
                slave_target_offset_bytes[slave] = (int32_t)(bit_offset / 8);
                found_target = 1;
                /* 我们不 break：继续累加 bit_offset，因后续项影响总偏移 */
            }
            bit_offset += bits;
        }
    }

    /* Tx (inputs) */
    if (sdo_read_u32(slave, tx_map_index, 0x00, &entries) == 0 && entries > 0) {
        uint32_t bit_offset = 0;
        for (i = 1; i <= entries; ++i) {
            uint32_t map_val = 0;
            if (sdo_read_u32(slave, tx_map_index, (uint8_t)i, &map_val) != 0) {
                break;
            }
            uint16_t idx = (uint16_t)((map_val >> 16) & 0xFFFF);
            uint8_t sub = (uint8_t)((map_val >> 8) & 0xFF);
            uint8_t bits = (uint8_t)(map_val & 0xFF);

            if (idx == IDX_ACTUAL_POS && sub == SUBIDX_0) {
                slave_actual_offset_bytes[slave] = (int32_t)(bit_offset / 8);
                found_actual = 1;
            }
            bit_offset += bits;
        }
    }

    if (!found_target) {
        fprintf(stderr, "Slave %d: TargetPos(0x%04X:0x%02X) not found in Rx PDO mapping. Using DEFAULT offset=%d bytes\n",
                slave, IDX_TARGET_POS, SUBIDX_0, DEFAULT_TARGET_OFFSET_BYTES);
    } else {
        printf("Slave %d: TargetPos offset = %d bytes\n", slave, slave_target_offset_bytes[slave]);
    }
    if (!found_actual) {
        fprintf(stderr, "Slave %d: ActualPos(0x%04X:0x%02X) not found in Tx PDO mapping. Using DEFAULT offset=%d bytes\n",
                slave, IDX_ACTUAL_POS, SUBIDX_0, DEFAULT_ACTUAL_OFFSET_BYTES);
    } else {
        printf("Slave %d: ActualPos offset = %d bytes\n", slave, slave_actual_offset_bytes[slave]);
    }

    return (found_target || found_actual) ? 0 : -1;
}

/* 将单个从站设置为 CSP（写 Mode of Operation 并尝试写 Controlword） */
static int configure_slave_csp(int slave)
{
    int ret = 0;
    int wret;
    uint8_t mode = 8; /* CSP mode = 8 (CiA) */
    uint16_t control = 0x0006; /* shutdown as first step (typical) */

    /* 写 Mode of Operation (0x6060 sub 0) : 1 byte */
    wret = ecx_SDOwrite(&ctx, slave, 0x6060, 0x00, FALSE, &mode, sizeof(mode), EC_TIMEOUTRXM);
    if (wret <= 0) {
        fprintf(stderr, "Slave %d: Failed to write ModeOfOperation (0x6060). SDO ret=%d\n", slave, wret);
        ret = -1;
    } else {
        printf("Slave %d: ModeOfOperation set to CSP (8)\n", slave);
    }

    /* 写 Controlword (0x6040 sub 0) : 2 bytes. 
       Sequence: Shutdown (0x0006) -> Switch On (0x0007/0x000F) -> Enable Operation (0x000F)
       具体值可能依厂商/驱动需要调整。这里尝试一个常见最小序列。 */
    wret = ecx_SDOwrite(&ctx, slave, 0x6040, 0x00, FALSE, &control, sizeof(control), EC_TIMEOUTRXM);
    if (wret <= 0) {
        fprintf(stderr, "Slave %d: Failed to write Controlword (shutdown). SDO ret=%d\n", slave, wret);
        /* 继续尝试后续写 */
    } else {
        printf("Slave %d: wrote Controlword 0x%04x (shutdown)\n", slave, control);
    }

    /* small delay then try enabling */
    usleep(100000); /* 100 ms */

    control = 0x000F; /* 启用/enable operation 常用 0x000F（根据设备可为 0x0007/0x000F） */
    wret = ecx_SDOwrite(&ctx, slave, 0x6040, 0x00, FALSE, &control, sizeof(control), EC_TIMEOUTRXM);
    if (wret <= 0) {
        fprintf(stderr, "Slave %d: Failed to write Controlword (enable). SDO ret=%d\n", slave, wret);
        ret = -1;
    } else {
        printf("Slave %d: wrote Controlword 0x%04x (enable)\n", slave, control);
    }

    /* 少量延时让从站进入使能状态 */
    usleep(100000);

    return ret;
}

int main(int argc, char *argv[])
{
    if (argc < 3) {
        printf("Usage: %s <ifname> <n_axis>\n", argv[0]);
        return 1;
    }
    const char *ifname = argv[1];
    int n_axis = atoi(argv[2]);
    if (n_axis <= 0 || n_axis > MAX_SLAVES) {
        fprintf(stderr, "n_axis must be 1..%d\n", MAX_SLAVES);
        return 1;
    }

    signal(SIGINT, sigint_handler);

    const double freq = 0.5;           /* Hz */
    const double amplitude = 10000.0;  /* encoder counts */
    double t_sec = 0.0;
    double dt = (double)CYCLE_NS / 1e9;

    /* init ctx */
    if (ecx_init(&ctx, ifname) == 0) {
        fprintf(stderr, "ecx_init on %s failed\n", ifname);
        return 1;
    }
    printf("ecx_init on %s succeeded\n", ifname);

    /* config init */
    ecx_config_init(&ctx);
    if (ctx.slavecount <= 0) {
        fprintf(stderr, "No slaves found!\n");
        ecx_close(&ctx);
        return 1;
    }
    printf("%d slaves found and configured.\n", ctx.slavecount);

    /* map + dc */
    ecx_config_map_group(&ctx, IOmap, 0);
    ecx_configdc(&ctx);

    /* 尝试为每个从站自动解析偏移并设置 CSP 模式 */
    for (int s = 1; s <= ctx.slavecount; ++s) {
        discover_offsets_for_slave(s);
        /* 如果你需要为前 n_axis 个轴都进行 CSP 设置，调用 configure_slave_csp */
        if (s <= n_axis) {
            configure_slave_csp(s);
        }
    }

    /* request OP */
    ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(&ctx, 0);

    /* wait for OP */
    int chk = 40;
    do {
        ecx_statecheck(&ctx, 0, EC_STATE_OPERATIONAL, 50000);
        if (ctx.slavelist[0].state == EC_STATE_OPERATIONAL) break;
        chk--;
    } while (chk > 0);

    if (ctx.slavelist[0].state != EC_STATE_OPERATIONAL) {
        fprintf(stderr, "Not all slaves reached OPERATIONAL. State=%d\n", ctx.slavelist[0].state);
        for (int i = 1; i <= ctx.slavecount; ++i)
            printf("Slave %d: state %d\n", i, ctx.slavelist[i].state);
        ecx_close(&ctx);
        return 1;
    }

    printf("All slaves operational. Starting cyclic exchange...\n");

    /* 周期准备 */
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);

    /* 主循环 */
    while (keeprunning) {
        ts.tv_nsec += CYCLE_NS;
        while (ts.tv_nsec >= 1000000000L) {
            ts.tv_nsec -= 1000000000L;
            ts.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);

        /* 接收 */
        ecx_receive_processdata(&ctx, EC_TIMEOUTRET);

        /* 对每轴读取实际位置并写目标位置 */
        for (int axis = 1; axis <= n_axis; ++axis) {
            if (axis > ctx.slavecount) break;

            uint8_t *inptr = ctx.slavelist[axis].inputs;
            uint8_t *outptr = ctx.slavelist[axis].outputs;
            if (!inptr || !outptr) continue;

            int32_t actual_off = slave_actual_offset_bytes[axis];
            int32_t target_off = slave_target_offset_bytes[axis];

            pos_t cur_pos = read_pos32(inptr + actual_off);

            double angle = 2.0 * M_PI * freq * t_sec;
            int32_t delta = (int32_t)(amplitude * sin(angle));
            pos_t target = (pos_t)((int64_t)cur_pos + (int64_t)delta);

            write_pos32(outptr + target_off, target);

            /* 如果你的驱动还需要 mode_of_operation 或 controlword 放在 PDO 中，
               这里也应该写 outputs 的对应字节（需先发现这些 PDO 的偏移） */
        }

        /* 发送 */
        ecx_send_processdata(&ctx);

        t_sec += dt;
    }

    /* 退出 */
    printf("Requesting INIT state and closing\n");
    ctx.slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(&ctx, 0);
    ecx_close(&ctx);

    return 0;
}
