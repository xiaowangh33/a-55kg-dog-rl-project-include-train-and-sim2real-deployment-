#include <chrono>        // std::chrono::microseconds 等时间工具
#include <cmath>         // std::fmod 等数学函数
#include <cstring>       // std::memcpy
#include <functional>    // std::bind
#include <memory>        // std::shared_ptr
#include <string>        // std::string
#include <thread>        // std::thread
#include <atomic>        // std::atomic
#include <mutex>         // std::mutex（当前未用，但方便日后扩展）

#include "rclcpp/rclcpp.hpp"          // ROS2 rclcpp 节点基础
#include "std_msgs/msg/int32.hpp"     // 位置话题消息类型
#include "std_srvs/srv/set_bool.hpp"  // 启用/禁用 RL 的服务类型

extern "C" {
#include "soem/soem.h"                // SOEM 主头文件
}

using namespace std::chrono_literals;

/* 说明：
 * 本文件实现一个 ROS2 节点，直接调用 SOEM API 控制 EtherCAT CiA-402 伺服。
 * 功能：
 *   - 初始化 EtherCAT 主站并仅控制从站1；
 *   - ROS 接口：发布 motor/actual_position、订阅 motor/target_position、提供 motor/enable 服务；
 *   - 独立线程维持 2ms EtherCAT 循环，保证实时性；
 *   - 采用 vendor 形式，将 SOEM 源码一起编译，方便移植。
 */

/* ========================= 常量与宏定义 ========================= */

#define EC_TIMEOUTMON        500               // 监控线程间隔（目前未显式使用，保留 SOEM 模式）
#define DEFAULT_CYCLE_TIME_US 2000             // 2ms 控制周期
#define MAX_SLAVES_TO_SCAN   4                 // 示例仅扫描前 4 个从站，可按需修改

/* CiA-402 对象索引，用于 SDO 读写 */
#define OBJ_MODE_OF_OP       0x6060
#define OBJ_MODE_OF_OP_DISP  0x6061
#define OBJ_TARGET_POS       0x607A
#define OBJ_STATUS_WORD      0x6041
#define OBJ_CONTROL_WORD     0x6040

/* 支持的模式定义（可根据驱动扩展） */
#define MODE_PROFILE_POSITION 1
#define MODE_CSP              8

/* CiA-402 控制字定义，方便控制状态机 */
#define CW_SHUTDOWN           0x0006
#define CW_SWITCH_ON          0x0007
#define CW_ENABLE_OPERATION   0x000F
#define CW_DISABLE_VOLTAGE    0x0000
#define CW_NEW_SETPOINT       0x001F
#define CW_FAULT_RESET        0x0080

/*====================== SOEM 全局上下文 ======================*/

static uint8 IOmap[4096];      // PDO 映射缓冲区
static int expectedWKC = 0;    // 期望 WKC
static ecx_contextt ctx;       // SOEM 上下文（包含从站列表、端口等）

/* ========================= 电机结构体 ========================= */

typedef struct {
  int slave_num;              // 从站编号
  uint8_t *inputs;            // 输入 PDO 指针（从站 -> 主站）
  uint8_t *outputs;           // 输出 PDO 指针（主站 -> 从站）
  int offset_status_word;     // 状态字偏移
  int offset_actual_pos;      // 实际位置偏移
  int offset_mode_display;    // 模式显示偏移
  int offset_control_word;    // 控制字偏移
  int offset_mode_of_op;      // 模式设置偏移
  int offset_target_pos;      // 目标位置偏移
  int8_t mode_of_operation;   // 当前模式
  int32_t actual_position;    // 实际位置（PDO 读取值）
  int32_t target_position;    // 最近一次下发的目标位置
  uint16_t status_word;       // 状态字缓存
  bool enabled;               // 是否已到 OPERATION_ENABLED
} motor_t;

static motor_t motor;

/* ========================= 工具函数 ========================= */
static inline int32_t read_s32(uint8_t *data, int offset)
{
  if (!data || offset < 0) return 0;
  int32_t value;
  std::memcpy(&value, data + offset, sizeof(int32_t));
  return value;
}

static inline uint16_t read_u16(uint8_t *data, int offset)
{
  if (!data || offset < 0) return 0;
  uint16_t value;
  std::memcpy(&value, data + offset, sizeof(uint16_t));
  return value;
}

static inline void write_s32(uint8_t *data, int offset, int32_t value)
{
  if (!data || offset < 0) return;
  std::memcpy(data + offset, &value, sizeof(int32_t));
}

static inline void write_u16(uint8_t *data, int offset, uint16_t value)
{
  if (!data || offset < 0) return;
  std::memcpy(data + offset, &value, sizeof(uint16_t));
}

static void update_motor_status(motor_t *m)
{
  if (!m || !m->inputs) return;
  m->status_word = read_u16(m->inputs, m->offset_status_word);
  m->actual_position = read_s32(m->inputs, m->offset_actual_pos);
  m->mode_of_operation = static_cast<int8_t>(m->inputs[m->offset_mode_display]);
}

static int init_motor(int slave)
{
  motor.slave_num = slave;
  motor.inputs = ctx.slavelist[slave].inputs;
  motor.outputs = ctx.slavelist[slave].outputs;
  motor.offset_status_word = 0;
  motor.offset_actual_pos = 4;
  motor.offset_mode_display = 8;
  motor.offset_control_word = 0;
  motor.offset_mode_of_op = 2;
  motor.offset_target_pos = 4;
  motor.enabled = false;
  return 0;
}

static int set_motor_mode(motor_t *m, int8_t mode)
{
  int wkc = ecx_SDOwrite(&ctx, m->slave_num, OBJ_MODE_OF_OP, 0x00, FALSE,
                         sizeof(mode), &mode, EC_TIMEOUTRXM);
  if (wkc <= 0) {
    return -1;
  }
  return 0;
}

static void enable_motor(motor_t *m)
{
  if (!m || !m->outputs) return;
  update_motor_status(m);
  uint16_t status = m->status_word;
  if (status & 0x0008) {
    write_u16(m->outputs, m->offset_control_word, CW_FAULT_RESET);
    return;
  }
  if ((status & 0x004F) == 0x0000) {
    write_u16(m->outputs, m->offset_control_word, CW_SHUTDOWN);
  } else if ((status & 0x006F) == 0x0021) {
    write_u16(m->outputs, m->offset_control_word, CW_SWITCH_ON);
  } else if ((status & 0x006F) == 0x0023) {
    write_u16(m->outputs, m->offset_control_word, CW_ENABLE_OPERATION);
    m->enabled = true;
  }
}

static void set_target_position(motor_t *m, int32_t position)
{
  if (!m || !m->outputs) return;
  write_s32(m->outputs, m->offset_target_pos, position);
  write_u16(m->outputs, m->offset_control_word, CW_ENABLE_OPERATION);
  m->target_position = position;
}

/* ========================= ROS2 节点 ========================= */

class SOEMMotorNode : public rclcpp::Node
{
public:
  SOEMMotorNode()
  : Node("soem_motor_node"),
    running_(true),
    motor_ready_(false),
    rl_control_enabled_(false),
    command_position_(0)
  {
    declare_parameter<std::string>("ifname", "enp2s0");             // 网卡名称
    declare_parameter<int>("cycle_time_us", DEFAULT_CYCLE_TIME_US); // EtherCAT 周期
    declare_parameter<bool>("use_csp_mode", true);                  // 是否使用 CSP 模式

    actual_position_pub_ = create_publisher<std_msgs::msg::Int32>(
      "motor/actual_position", 10);    // 发布实际位置，供 RL/上层读取

    target_position_sub_ = create_subscription<std_msgs::msg::Int32>(
      "motor/target_position", 10,
      std::bind(&SOEMMotorNode::target_position_callback, this, std::placeholders::_1)); // 订阅 RL 目标

    enable_service_ = create_service<std_srvs::srv::SetBool>(
      "motor/enable",
      std::bind(&SOEMMotorNode::enable_service_callback, this,
                std::placeholders::_1, std::placeholders::_2));     // 通过服务启停 RL 写入

    soem_initialized_.store(false);
    ethercat_thread_ = std::thread(&SOEMMotorNode::ethercat_worker, this);
  }

  ~SOEMMotorNode() override
  {
    running_ = false;
    if (ethercat_thread_.joinable()) {
      ethercat_thread_.join();
    }
    shutdown_soem();
  }

private:
  void target_position_callback(const std_msgs::msg::Int32::SharedPtr msg)
  {
    command_position_.store(msg->data);       // 记录 RL 下发的目标位置
    rl_control_enabled_.store(true);          // 收到命令后自动认为 RL 控制开启
  }

  void enable_service_callback(const std_srvs::srv::SetBool::Request::SharedPtr request,
                               std_srvs::srv::SetBool::Response::SharedPtr response)
  {
    rl_control_enabled_.store(request->data);  // true=允许 RL 写入，false=保持当前位置
    response->success = true;
    response->message = request->data ? "强化学习控制已启用" : "强化学习控制已暂停";
  }

  bool setup_soem()
  {
    std::string ifname = get_parameter("ifname").as_string();
    RCLCPP_INFO(get_logger(), "尝试在接口 %s 上初始化 EtherCAT", ifname.c_str());
    if (!ecx_init(&ctx, ifname.c_str())) {
      RCLCPP_ERROR(get_logger(), "无法初始化接口 %s", ifname.c_str());
      return false;
    }
    if (ecx_config_init(&ctx) <= 0) {
      RCLCPP_ERROR(get_logger(), "未找到任何 EtherCAT 从站");
      return false;
    }
    ecx_config_map_group(&ctx, IOmap, 0);   // 映射 PDO
    ecx_configdc(&ctx);                     // 配置分布式时钟（若驱动支持）

    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 3);
    init_motor(1);

    bool use_csp = get_parameter("use_csp_mode").as_bool();
    if (set_motor_mode(&motor, use_csp ? MODE_CSP : MODE_PROFILE_POSITION) != 0) {
      RCLCPP_WARN(get_logger(), "SDO 设置模式失败，后续将使用 PDO fallback");
    } else {
      RCLCPP_INFO(get_logger(), "从站1模式设置为 %s", use_csp ? "CSP" : "Profile Position");
    }

    ctx.slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(&ctx, 0);
    ec_groupt *group = &ctx.grouplist[0];
    expectedWKC = (group->outputsWKC * 2) + group->inputsWKC;
    soem_initialized_.store(true);
    return true;
  }

  void shutdown_soem()
  {
    if (!soem_initialized_.load()) {
      return;
    }
    write_u16(motor.outputs, motor.offset_control_word, CW_DISABLE_VOLTAGE);  // 关闭输出
    ecx_send_processdata(&ctx);                                              // 推送一次 PDO 确认
    ctx.slavelist[0].state = EC_STATE_INIT;                                  // 回到 INIT
    ecx_writestate(&ctx, 0);                                                 // 写入状态
    ecx_close(&ctx);                                                         // 关闭端口
    soem_initialized_.store(false);
  }

  void ethercat_worker()
  {
    if (!setup_soem()) {
      RCLCPP_ERROR(get_logger(), "SOEM 初始化失败，退出线程");
      running_ = false;
      return;
    }

    const int cycle_time_us = get_parameter("cycle_time_us").as_int();

    RCLCPP_INFO(get_logger(),
                "EtherCAT 循环启动：周期=%d us，topic= motor/actual_position",
                cycle_time_us);

    while (running_) {
      ecx_send_processdata(&ctx);
      int wkc = ecx_receive_processdata(&ctx, EC_TIMEOUTRET);

      if (wkc >= expectedWKC) {
        update_motor_status(&motor);
        enable_motor(&motor);                    // 驱动状态机

        if (motor.enabled) {
          motor_ready_ = true;
          int32_t target = motor.actual_position;
          if (rl_control_enabled_.load()) {
            target = command_position_.load();
          }
          set_target_position(&motor, target);   // 写入 PDO 控制电机位置

          std_msgs::msg::Int32 msg;
          msg.data = motor.actual_position;
          actual_position_pub_->publish(msg);    // 输出当前实测位置
        }
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "WKC 不足：当前=%d 期望=%d", wkc, expectedWKC);
      }

      if (!rclcpp::ok()) {
        running_ = false;
        break;
      }
      std::this_thread::sleep_for(std::chrono::microseconds(cycle_time_us));
    }
  }

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr actual_position_pub_;   // 实际位置发布器
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr target_position_sub_; // 目标位置订阅
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;        // RL 启动服务

  std::thread ethercat_thread_;             // EtherCAT 循环线程
  std::atomic<bool> running_;               // 线程运行标志
  std::atomic<bool> motor_ready_;           // 电机是否已就绪
  std::atomic<bool> rl_control_enabled_;    // RL 目标是否生效
  std::atomic<bool> soem_initialized_;      // SOEM 是否已初始化
  std::atomic<int32_t> command_position_;   // 最新目标位置（脉冲）
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);                      // 初始化 ROS2
  auto node = std::make_shared<SOEMMotorNode>(); // 创建节点实例（自动启动 EtherCAT 线程）
  rclcpp::spin(node);                            // 进入 ROS 事件循环
  rclcpp::shutdown();                            // 正常退出
  return 0;
}

