/**
 * @file urdf_zero_reset_main.cpp
 * @brief 独立可执行：12 关节按真机标定（4369 counts/°、锚点见 Mydog_integrated_hardware_interface.hpp）
 *        缓慢运动到 URDF=0，用于上电后复位检查。
 *
 * 用法:
 *   ./urdf_zero_reset <EtherCAT网卡> [IMU串口] [轨迹时长秒] [IMU波特率]
 * 例:
 *   sudo ./urdf_zero_reset enp2s0 /dev/ttyUSB0 25 921600
 *
 * 力矩/速度上限：与 ethercat_motor_controller.hpp 一致（MAX_TORQUE=25% 额定力矩，MAX_MOTOR_SPEED=30）。
 */

#include "hardware/Mydog_integrated_hardware_interface.hpp"
#include "quardLeg_defines.h"
#include "SOEM_data_shm.h"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <thread>
#include <cstring>

using namespace types;
using namespace interface;

namespace {

float CubicSplinePos(float x0, float v0, float xf, float vf, float t, float T) {
    if (t >= T) {
        return xf;
    }
    const float T3 = T * T * T;
    const float T2 = T * T;
    float a = (vf * T - 2.f * xf + v0 * T + 2.f * x0) / T3;
    float b = (3.f * xf - vf * T - 2.f * v0 * T - 3.f * x0) / T2;
    float c = v0;
    float d = x0;
    return a * t * t * t + b * t * t + c * t + d;
}

float CubicSplineVel(float x0, float v0, float xf, float vf, float t, float T) {
    if (t >= T) {
        return 0.f;
    }
    const float T3 = T * T * T;
    const float T2 = T * T;
    float a = (vf * T - 2.f * xf + v0 * T + 2.f * x0) / T3;
    float b = (3.f * xf - vf * T - 2.f * v0 * T - 3.f * x0) / T2;
    float c = v0;
    return 3.f * a * t * t + 2.f * b * t + c;
}

}  // namespace

/** EtherCATMotorController::Start 依赖 sbf_soem_motor->pdata 指向 MOTOR_DATA（与 rl_deploy 共享内存布局一致） */
static SOEM_MOTOR_DATA g_soem_motor_storage;
static share_mem g_soem_shm_stub;

static void InitStandaloneSoemMotorShm() {
    std::memset(&g_soem_motor_storage, 0, sizeof(g_soem_motor_storage));
    std::memset(&g_soem_shm_stub, 0, sizeof(g_soem_shm_stub));
    g_soem_shm_stub.pdata = &g_soem_motor_storage;
    sbf_soem_motor = &g_soem_shm_stub;
}

int main(int argc, char** argv) {
    std::string ec_if = "enp2s0";
    std::string imu_port = "/dev/ttyUSB0";
    double duration_sec = 25.0;
    int imu_baud = 921600;

    if (argc >= 2) {
        ec_if = argv[1];
    }
    if (argc >= 3) {
        imu_port = argv[2];
    }
    if (argc >= 4) {
        duration_sec = std::atof(argv[3]);
    }
    if (argc >= 5) {
        imu_baud = std::atoi(argv[4]);
    }

    if (duration_sec < 0.5) {
        std::cerr << "[错误] 轨迹时长过短，建议 >= 5 s\n";
        return 1;
    }

    std::cout << "========== URDF 零位复位检查 ==========\n";
    std::cout << "EtherCAT: " << ec_if << "\n";
    std::cout << "IMU: " << imu_port << " @ " << imu_baud << "\n";
    std::cout << "轨迹时长: " << duration_sec << " s（三次多项式，端点速度 0）\n";
    std::cout << "目标: 各关节 URDF 角 = 0（与标定锚点编码器一致）\n";
    std::cout << "力矩/速度: 见 ethercat_motor_controller.hpp（MAX_TORQUE=25% 额定，MAX_MOTOR_SPEED=30）\n\n";

    InitStandaloneSoemMotorShm();

    MydogIntegratedHardwareInterface hw("Mydog", imu_port, imu_baud, ec_if, false, 10.0);
    hw.Start();

    // EtherCAT 进 OP + 首帧 PDO 往往在 Start() 返回后仍需几秒；总等待与硬件接口一致放宽
    int wait_ms = 0;
    constexpr int kMaxEncoderWaitMs = 180000;  // 3 分钟
    while (!hw.IsInitialEncoderReady() && wait_ms < kMaxEncoderWaitMs) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        wait_ms += 20;
        if (wait_ms % 5000 == 0) {
            std::cout << "[复位] 等待编码器首帧... " << (wait_ms / 1000) << " s（EtherCAT 未就绪时不会采样）\n";
        }
    }
    if (!hw.IsInitialEncoderReady()) {
        std::cerr << "[错误] 编码器首帧未就绪（超时 " << (kMaxEncoderWaitMs / 1000)
                  << " s）。请确认网卡正确、从站已全部进 OP，且未与其他程序抢占 EtherCAT。\n";
        hw.Stop();
        return 1;
    }

    VecXf q0 = hw.GetJointPosition();
    VecXf q_goal = VecXf::Zero(12);
    MatXf cmd = MatXf::Zero(12, 5);

    VecXf kp(12);
    VecXf kd(12);
    for (int i = 0; i < 12; ++i) {
        const int j = i % 3;
        if (j < 2) {
            kp(i) = 85.f;
            kd(i) = 2.2f;
        } else {
            kp(i) = 110.f;
            kd(i) = 2.8f;
        }
    }
    cmd.col(0) = kp;
    cmd.col(2) = kd;
    cmd.col(4).setZero();

    const float T = static_cast<float>(duration_sec);
    const float hold_extra = 2.0f;
    auto t_start = std::chrono::steady_clock::now();
    float last_log_t = -1.f;

    while (true) {
        const auto now = std::chrono::steady_clock::now();
        const float t =
            std::chrono::duration<float>(now - t_start).count();
        if (t > T + hold_extra) {
            break;
        }

        float tp = t;
        if (tp > T) {
            tp = T;
        }

        for (int i = 0; i < 12; ++i) {
            const float p = CubicSplinePos(q0(i), 0.f, q_goal(i), 0.f, tp, T);
            const float v = (t < T) ? CubicSplineVel(q0(i), 0.f, q_goal(i), 0.f, tp, T) : 0.f;
            cmd(i, 1) = p;
            cmd(i, 3) = v;
        }

        hw.SetJointCommand(cmd);

        if (t - last_log_t >= 1.0f) {
            last_log_t = t;
            std::cout << "[复位] t=" << std::fixed << std::setprecision(1) << t << " s / " << (T + hold_extra)
                      << " s\n";
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    VecXf qf = hw.GetJointPosition();
    const char* names[] = {"FL_HipX", "FL_HipY", "FL_Knee", "FR_HipX", "FR_HipY", "FR_Knee",
                           "HL_HipX", "HL_HipY", "HL_Knee", "HR_HipX", "HR_HipY", "HR_Knee"};

    std::cout << "\n========== 结束：关节角 (URDF rad) ==========\n";
    std::cout << std::fixed << std::setprecision(5);
    for (int i = 0; i < 12; ++i) {
        std::cout << "  " << names[i] << ": q=" << qf(i) << "  Δq=" << (qf(i) - q_goal(i)) << "\n";
    }
    std::cout << "==========================================\n";

    hw.Stop();
    return 0;
}
