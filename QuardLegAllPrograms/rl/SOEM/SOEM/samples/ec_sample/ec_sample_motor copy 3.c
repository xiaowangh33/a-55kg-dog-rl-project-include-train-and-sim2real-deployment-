#include <stdio.h>
#include <string.h>
#include <math.h>
#include <inttypes.h>
#include <unistd.h>
#include "soem/soem.h"

#define NSEC_PER_SEC   1000000000
#define EC_TIMEOUTMON  500
#define PI              3.14159265358979323846

// --- 兼容性宏（如果 SOEM 版本过旧没有这些宏，可直接启用） ---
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

static char IOmap[4096];
static int expectedWKC;
static volatile int wkc;
static boolean needlf;
static volatile int stop = 0;
static ecx_contextt ctx;

void cyclic_task(void)
{
    int i;
    int32 pos_actual[EC_MAXSLAVE];
    int32 pos_target[EC_MAXSLAVE];
    uint16 status_word[EC_MAXSLAVE];
    uint16 control_word;
    double t = 0.0;
    double freq = 0.25;  // Hz

    printf("Cyclic CSP motion start\n");

    while (!stop)
    {
        ecx_send_processdata(&ctx);
        wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);

        if (wkc >= expectedWKC)
        {
            for (i = 1; i <= ctx.slavecount; i++)
            {
                uint8 *inputs = ctx.slavelist[i].inputs;
                uint8 *outputs = ctx.slavelist[i].outputs;

                // 尝试自动根据 PDO 匹配（此处假定标准 CiA402 映射）
                // 从站实际情况可根据 ESI 文件调整
                pos_actual[i] = EC_READ_S32(inputs);        // 0x6064:00 位置反馈
                status_word[i] = EC_READ_U16(inputs + 4);   // 0x6041:00 状态字

                // 启动时发送使能序列
                control_word = EC_READ_U16(outputs + 2);
                if ((status_word[i] & 0x004F) == 0x0040)
                    control_word = 0x0006; // Ready to Switch On
                else if ((status_word[i] & 0x006F) == 0x0021)
                    control_word = 0x0007; // Switched On
                else if ((status_word[i] & 0x027F) == 0x0233)
                    control_word = 0x000F; // Enable Operation
                else
                    control_word = 0x000F;

                EC_WRITE_U16(outputs + 2, control_word);

                // 生成正弦轨迹
                double delta = 1000.0 * sin(2.0 * PI * freq * t);
                pos_target[i] = pos_actual[i] + (int32_t)delta;

                EC_WRITE_S32(outputs, pos_target[i]);   // 目标位置
            }

            t += 0.002;  // 假设 2ms 循环

            if ((int)(t * 1000) % 100 == 0)
                printf("\rTime %.3f s  Pos[1]=%d  WKC=%d    ", t, pos_actual[1], wkc);
            fflush(stdout);
        }

        usleep(2000); // 2ms 周期
    }
}

int main(int argc, char *argv[])
{
    printf("SOEM CSP Motion Demo\n");

    if (argc > 1)
    {
        if (ecx_init(&ctx,argv[1]))
        {
            printf("EtherCAT init on %s succeeded.\n", argv[1]);

            if (ecx_config_init(&ctx) > 0)
            {
                printf("%d slaves found and configured.\n", ctx.slavecount);
                ecx_config_map_group(&ctx, IOmap, 0);
                ecx_configdc(&ctx);

                printf("Slaves mapped, state to SAFE_OP.\n");
                ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);

                printf("Request operational state for all slaves.\n");
                ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
                ecx_writestate(&ctx, 0);
                expectedWKC = (ctx.grouplist[0].outputsWKC * 2) + ctx.grouplist[0].inputsWKC;

                // 等待进入 OP
                int chk = 40;
                do {
                    ecx_send_processdata(&ctx);
                    ecx_receive_processdata(&ctx, EC_TIMEOUTRET);
                    ecx_statecheck(&ctx, 0, EC_STATE_OPERATIONAL, 50000);
                } while (chk-- && (ctx.slavelist[0].state != EC_STATE_OPERATIONAL));

                if (ctx.slavelist[0].state == EC_STATE_OPERATIONAL)
                {
                    printf("Operational state reached.\n");
                    cyclic_task();
                }
                else
                {
                    printf("Not all slaves reached operational state.\n");
                }

                ctx.slavelist[0].state = EC_STATE_INIT;
                ecx_writestate(&ctx, 0);
                ecx_close(&ctx);
            }
            else
                printf("No slaves found!\n");
        }
        else
            printf("No socket connection on %s\n", argv[1]);
    }
    else
    {
        printf("Usage: ec_csp_sin_motion <ifname>\n");
        printf("ifname = eth0, enp3s0, etc.\n");
    }

    printf("\nEnd program.\n");
    return 0;
}
