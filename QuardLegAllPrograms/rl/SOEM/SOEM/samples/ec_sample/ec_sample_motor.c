#include "soem_cia_402.h"
#include <signal.h>


/* ========================= 示例 main：集成 SOEM 循环 ========================= */

static char IOmap[4096];
static int expectedWKC;
static volatile int wkc;
static volatile int stop_program = 0;
static ecx_contextt ctx_global;

//#define POWER_ON_ENABLE


static volatile int keeprunning = 1;
void sigint_handler(int sig) { (void)sig; stop_program = 1; }

static int cycle = 0;
static int64_t cycletime = 1000000;
static OSAL_THREAD_HANDLE threadrt;
static int mappingdone, dorun, inOP, dowkccheck;
#define NSEC_PER_SEC  1000000000
static int64 syncoffset = 500000;
static int64 timeerror;
static float pgain = 0.01f;
static float igain = 0.00002f;
/* add ns to ec_timet */
void add_time_ns(ec_timet *ts, int64 addtime)
{
   ec_timet addts;

   addts.tv_nsec = addtime % NSEC_PER_SEC;
   addts.tv_sec = (addtime - addts.tv_nsec) / NSEC_PER_SEC;
   osal_timespecadd(ts, &addts, ts);
}
/* PI calculation to get linux time synced to DC time */
void ec_sync(int64 reftime, int64 cycletime, int64 *offsettime)
{
   static int64 integral = 0;
   int64 delta;
   delta = (reftime - syncoffset) % cycletime;
   if (delta > (cycletime / 2))
   {
      delta = delta - cycletime;
   }
   timeerror = -delta;
   integral += timeerror;
   *offsettime = (int64)((timeerror * pgain) + (integral * igain));
}
/* Cyclic RT EtherCAT thread */
OSAL_THREAD_FUNC_RT ecatthread(void)
{
   ec_timet ts;
   int ht;
   static int64_t toff = 0;

   dorun = 0;
   while (!mappingdone)
   {
      osal_usleep(100);
   }
   osal_get_monotonic_time(&ts);
   ht = (ts.tv_nsec / 1000000) + 1; /* round to nearest ms */
   ts.tv_nsec = ht * 1000000;
   ecx_send_processdata(&ctx_global);
   while (1)
   {
      /* calculate next cycle start */
      add_time_ns(&ts, cycletime + toff);
      /* wait to cycle start */
      osal_monotonic_sleep(&ts);
      if (dorun > 0)
      {
         cycle++;
         wkc = ecx_receive_processdata(&ctx_global, EC_TIMEOUTRET);
         if (wkc != expectedWKC)
            dowkccheck++;
         else
            dowkccheck = 0;

         if (ctx_global.slavelist[0].hasdc && (wkc > 0))
         {
            /* calculate toff to get linux time and DC synced */
            ec_sync(ctx_global.DCtime, cycletime, &toff);
         }
         ecx_mbxhandler(&ctx_global, 0, 4);
         ecx_send_processdata(&ctx_global);
      }
   }
}

void cyclic_loop(axis_group_t *group)
{
    double t = 0.0;
    double freq = 0.2;
    printf("Entering cyclic loop...\n");
    while (!stop_program)
    {
        ecx_send_processdata(&ctx_global);
        wkc = ecx_receive_processdata(&ctx_global, EC_TIMEOUTRET);

        if (wkc >= expectedWKC)
        {
            /* 刷新输入 cache */
            axis_group_update_inputs(group);

            /* 在这里可实现更复杂的控制逻辑；示例：每轴发送基于实际位置的偏移 */
            #ifdef POWER_ON_ENABLE
            for (int i = 0; i < group->count; ++i) {
                cia402_axis_t *ax = group->axes[i];
                double delta = 1000.0 * sin(2.0*M_PI*freq*t + i*0.5);
                int32_t new_target = ax->actual_position + (int32_t)delta;
                cia402_axis_write_target_position(ax, new_target);

                /* 如果还没启用，则调用简化启动序列（仅示例） */
                if (!ax->enabled) {
                    cia402_axis_power_on(ax);
                }
            }
            #endif
            
            /* 输出状态（每 100 ms） */
            if (((int)(t*1000) % 100) == 0)
            {
                for (int i = 0; i < group->count; ++i)
                {
                    printf("\rTime %.3f s  Pos[%d]=%d  WKC=%d    ", t, i, group->axes[0]->actual_position, wkc);
                }
            }
                

            t += 0.002; /* 假设 2ms 周期 */
        }

        usleep(2000);
    }
}

static int mappingdone, dorun, inOP, dowkccheck;
/* 在真实产品中你应该实现干净的 signal handler */
int main(int argc, char *argv[])
{
    signal(SIGINT, sigint_handler);


    if (argc < 2) {
        printf("Usage: %s <ifname>\n", argv[0]);
        return 1;
    }

    /*1. 初始化并扫描从站*/


    char *ifname = argv[1];
    printf("SOEM CiA402 AxisGroup Demo on %s\n", ifname);
    if (!ecx_init(&ctx_global, ifname)) {
        printf("ecx_init on %s failed\n", ifname);
        return -1;
    }
    if (ecx_config_init(&ctx_global) <= 0) {
        printf("No slaves found!\n");
        ecx_close(&ctx_global);
        return -1;
    }
    printf("%d slaves found\n", ctx_global.slavecount);
    if(ctx_global.slavecount>0)
    {
         /* create process data thread */
        osal_thread_create_rt(&threadrt, 128000, &ecatthread, NULL);

        ec_groupt *group = &ctx_global.grouplist[0];
         ecx_config_map_group(&ctx_global, IOmap, 0);
         expectedWKC = (group->outputsWKC * 2) + group->inputsWKC;
         printf("%d slaves found and configured.\n", ctx_global.slavecount);

         printf("segments : %d : %d %d %d %d\n",
                group->nsegments,
                group->IOsegment[0],
                group->IOsegment[1],
                group->IOsegment[2],
                group->IOsegment[3]);

         /* Configure distributed clocks */
         mappingdone = 1;
         ecx_configdc(&ctx_global);

         /* Add all CoE slaves to cyclic mailbox handler */
         int sdoslave = -1;
         for (int si = 1; si <= ctx_global.slavecount; si++)
         {
            ec_slavet *slave = &ctx_global.slavelist[si];
            if (slave->CoEdetails > 0)
            {
               ecx_slavembxcyclic(&ctx_global, si);
               sdoslave = si;
               printf(" Slave %d added to cyclic mailbox handler\n", si);
            }
         }
         /* Let network sync to clocks */
         dorun = 1;
         osal_usleep(1000000);

         /* 关键：等待所有从站进入 SAFE_OP 状态（参考 slaveinfo.c）*/
         /* ecx_config_map_group 内部会将从站切换到 SAFE_OP，但需要等待完成 */
         printf("等待所有从站进入 PRO——OP 状态...\n");
         ctx_global.slavelist[0].state=EC_STATE_SAFE_OP;
         ecx_writestate(&ctx_global,0);
         ecx_statecheck(&ctx_global, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 10);

         for (int i = 0; i <= ctx_global.slavecount; i++)
         {
            ecx_readstate(&ctx_global);
            printf("从站 %d 状态=%02x 状态码=%04x\n",
                         i, ctx_global.slavelist[i].state, ctx_global.slavelist[i].ALstatuscode);
         }

    }
    else
    {
        return 0;
    }
    

    

    /*2. 重新配置 PDO 映射*/
    /*3. 读取并打印 0x1C12/0x1C13，验证 offset 是否匹配 */
    configureDriverPDO(&ctx_global);


    return 0;

    

    
    /*4. map IO（根据修改后的 PDO 结构生成 IOmap）*/
    int ret3=ecx_config_map_group(&ctx_global, IOmap, 0);
    printf("ecx_config_map_group: %d\n",ret3);

    /*5. 分布式时钟设置（可选）*/
    int ret4=ecx_configdc(&ctx_global);
    printf("ecx_configdc: %d\n",ret4);

    ctx_global.slavelist[0].state = EC_STATE_SAFE_OP;
    int ret5=ecx_writestate(&ctx_global, 0);
    ret5=ecx_statecheck(&ctx_global, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);
    printf("ecx_statecheck: 0x%x\n",ret5);

    /* 6. 切换到 OP ,并等待*/
    ctx_global.slavelist[0].state = EC_STATE_OPERATIONAL;
    int ret6=ecx_writestate(&ctx_global, 0);
    ret6=ecx_statecheck(&ctx_global, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE);
    printf("ecx_statecheck: 0x%x\n",ret6);

    


    expectedWKC = (ctx_global.grouplist[0].outputsWKC * 2) + ctx_global.grouplist[0].inputsWKC;
    int chk = 40;
    do {
        ecx_send_processdata(&ctx_global);
        ecx_receive_processdata(&ctx_global, EC_TIMEOUTRET);
        ecx_statecheck(&ctx_global, 0, EC_STATE_OPERATIONAL, 50000);
    } while (--chk && (ctx_global.slavelist[0].state != EC_STATE_OPERATIONAL));

    if (ctx_global.slavelist[0].state != EC_STATE_OPERATIONAL) {
        printf("Not all slaves reached OPER state\n");
        ecx_close(&ctx_global);
        return -1;
    }


    /*7.  创建 axis 及axis group 实例（示例：把所有物理从站作为轴） */
    int axis_count = ctx_global.slavecount; /* 注意： ctx.slavecount 包含主站占位，实际可能需要 1..N */
    cia402_axis_t **axes = (cia402_axis_t **)calloc(axis_count, sizeof(cia402_axis_t *));
    int real_count = 0;
    for (int s = 1; s <= ctx_global.slavecount; ++s) {
        if (ctx_global.slavelist[s].hasdc) {
            /* 作为示例我们把带 DC 的从站视为一个轴（实际选择依据可不同） */
            axes[real_count++] = cia402_axis_create(&ctx_global, s);
        } else {
            /* 仍可视为轴，视设备而定 */
            axes[real_count++] = cia402_axis_create(&ctx_global, s);
        }
    }
    axis_group_t *group = axis_group_create(&ctx_global, axes, real_count);

    /*8. 使能所有的电机 */
    #ifdef POWER_ON_ENABLE
    axis_group_power_on(group);
    #endif

    /*9. 运行 */
    printf("Starting cyclic loop with %d axes\n", group->count);
    cyclic_loop(group);

    /* 清理 */
    axis_group_power_off(group);
    axis_group_destroy(group);
    for (int i = 0; i < real_count; ++i) cia402_axis_destroy(axes[i]);
    free(axes);

    ctx_global.slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(&ctx_global, 0);
    ecx_close(&ctx_global);
    printf("\nEnd.\n");
    return 0;
}

