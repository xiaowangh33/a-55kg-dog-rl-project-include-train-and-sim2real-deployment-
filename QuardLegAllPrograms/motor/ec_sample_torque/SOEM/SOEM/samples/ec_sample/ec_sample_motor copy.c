/* soem_csp_sin_multi_axis.c
   示例：SOEM + CSP 多轴 sin 位置控制
   编译示例：gcc -O2 -std=c99 -o soem_csp_sin_multi_axis soem_csp_sin_multi_axis.c -lrt
   运行：sudo ./soem_csp_sin_multi_axis <ifname> <n_axis>
   说明：把 TODO 的偏移和单位换成你设备实际值
*/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <signal.h>
#include <inttypes.h>
#include "soem/soem.h"


#define CYCLE_NS       1000000L   /* 1 ms */
#define MAX_SLAVES     32

static volatile int keeprunning = 1;
void sigint_handler(int sig) { (void)sig; keeprunning = 0; }

/* === TODO: 根据你设备的 PDO 映射填写偏移（以字节为单位） ===
   例如，如果某从站 outputs 的第 0..3 字节是 Target position (32-bit)，
   那么 TARGET_OFFSET = 0；如果是从第 8 字节开始，则 TARGET_OFFSET = 8。
   同理 ACTUAL_OFFSET 指 PositionActualValue 在 inputs 中的偏移。
   这些偏移通常由厂商 PDO 映射或 ESI 文件给出。 */
#define TARGET_OFFSET  0   /* bytes offset inside ctx.slavelist[sl].outputs */
#define ACTUAL_OFFSET  0   /* bytes offset inside ctx.slavelist[sl].inputs */

/* 如果某些驱动使用 64-bit 位置（int64），改用 int64_t 并修改读写 */
typedef int32_t pos_t;

/* IOmap 容器指针（SOEM 要求）*/
static uint8_t IOmap[4096];

/* helper to read/write little-endian 32-bit signed at pointer p */
static inline pos_t read_pos32(uint8_t *p) {
    int32_t v;
    memcpy(&v, p, sizeof(int32_t));
    return (pos_t)v;
}
static inline void write_pos32(uint8_t *p, pos_t v) {
    int32_t vv = (int32_t)v;
    memcpy(p, &vv, sizeof(int32_t));
}

static ecx_contextt ctx;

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

    /* sin 参数（按需修改） */
    const double freq = 0.5;           /* Hz */
    const double amplitude = 10000.0;  /* 单位：encoder counts（必须与设备单位一致） */

    /* 初始化 SOEM */
    if (ecx_init(&ctx, ifname)== 0) {
        fprintf(stderr, "ec_init on %s failed\n", ifname);
        return 1;
    }
    printf("ec_init on %s succeeded\n", ifname);

    /* 探测并配置从站（不自动映射到 DC，仅演示） */
    ecx_config_init(&ctx);
    if (ctx.slavecount <= 0) {
        fprintf(stderr, "No slaves found!\n");
        ecx_close(&ctx);
        return 1;
    }
    printf("%d slaves found and configured.\n", ctx.slavecount);

    /* map processdata 到 IOmap（必须在 eeprom/配置后调用）*/
    ecx_config_map_group(&ctx, IOmap, 0);
    ecx_configdc(&ctx); /* 如果使用 DC，同步设置在此调用 */

    /* 把所有从站切换到 SAFE_OP，然后 OPERATIONAL */
    ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(&ctx, 0);
    ecx_statecheck(&ctx, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE);


    int chk = 40;
    /* 等待 OP */
    do {
        ecx_statecheck(&ctx, 0, EC_STATE_OPERATIONAL, 50000);
        if (ctx.slavelist[0].state == EC_STATE_OPERATIONAL) break;
        chk--;
    } while (chk > 0);

    if (ctx.slavelist[0].state != EC_STATE_OPERATIONAL) {
        fprintf(stderr, "Not all slaves reached OPERATIONAL. Current state: %d\n", ctx.slavelist[0].state);
        /* 可以打印每个从站状态调试 */
        for (int i = 1; i <= ctx.slavecount; ++i) {
            printf("Slave %d: state %d\n", i, ctx.slavelist[i].state);
        }
        ecx_close(&ctx);
        return 1;
    }

    printf("All slaves operational. Starting cyclic exchange...\n");

    /* 周期调度准备 */
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);

    double t_sec = 0.0;
    double dt = (double)CYCLE_NS / 1e9;

    /* 主循环 */
    while (keeprunning) {
        /* wait next period (simple absolute sleep) */
        ts.tv_nsec += CYCLE_NS;
        while (ts.tv_nsec >= 1000000000L) {
            ts.tv_nsec -= 1000000000L;
            ts.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);

        /* 接收 process data */
        ecx_receive_processdata(&ctx, EC_TIMEOUTRET);

        /* 对每个轴读取实际位置并写目标位置 */
        for (int axis = 1; axis <= n_axis; ++axis) {
            if (axis > ctx.slavecount) break;

            /* 注意：ctx.slavelist[axis].inputs/outputs 可能为 NULL（取决于 PDO 映射）
               必须确保你的从站确实在 inputs/outputs 中映射了位置字。 */
            if (ctx.slavelist[axis].inputs == NULL || ctx.slavelist[axis].outputs == NULL) {
                /* 继续但打印一次警告 */
                static int warned = 0;
                if (!warned) {
                    fprintf(stderr, "Warning: some slave inputs/outputs NULL. Check PDO mapping.\n");
                    warned = 1;
                }
                continue;
            }

            uint8_t *in_ptr = ctx.slavelist[axis].inputs + ACTUAL_OFFSET;
            uint8_t *out_ptr = ctx.slavelist[axis].outputs + TARGET_OFFSET;

            pos_t cur_pos = read_pos32(in_ptr);

            /* 计算目标：以当前位置为中心的 sin 运动 */
            double angle = 2.0 * M_PI * freq * t_sec;
            int32_t delta = (int32_t)(amplitude * sin(angle));
            pos_t target = (pos_t)( (int64_t)cur_pos + (int64_t)delta );

            write_pos32(out_ptr, target);

            /* （可选）在需要时写入控制字 / mode of operation 等 PDO，这里不展开 */
        }

        /* 发送 process data */
        ecx_send_processdata(&ctx);

        /* advance time */
        t_sec += dt;
    }

    /* 停止并回到 SAFE_OP / INIT */
    printf("Requesting INIT state and closing\n");
    ctx.slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(&ctx, 0);
    ecx_close(&ctx);

    return 0;
}
