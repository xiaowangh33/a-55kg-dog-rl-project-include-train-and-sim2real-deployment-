# SOEM ROS2 节点封装

该目录提供了一个最小可运行的 ROS2 包（`soem_ros2_node`），
用于在 Ubuntu 22.04 / ROS2 Humble 环境下运行 SOEM CiA‑402 电机控制示例，
并向外暴露强化学习可调用的接口：

- Topic `motor/actual_position` (`std_msgs/msg/Int32`)：发布电机当前位置；
- Topic `motor/target_position` (`std_msgs/msg/Int32`)：订阅目标位置，实现位控；
- Service `motor/enable` (`std_srvs/srv/SetBool`)：启用 / 暂停来自 RL 的目标写入。

## 1. 拷贝到 ROS2 工作区

```bash
mkdir -p ~/ros2_ws/src
cp -r /path/to/SOEM/ros2/soem_ros2_node ~/ros2_ws/src/
# 将 /path/to/SOEM 替换成你本地 SOEM 仓库的真实路径
```
## 2. colcon 构建

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select soem_ros2_node
source install/setup.bash
```

> **注意**  
> 本包已内置 `third_party/SOEM`，不再依赖外部路径；
> 只需复制 `soem_ros2_node` 目录即可构建。

## 3. 运行

```bash
ros2 launch soem_ros2_node soem_motor.launch.py
```

关键参数说明（`launch/soem_motor.launch.py`）：

| 参数 | 说明 |
|------|------|
| `ifname` | EtherCAT 网口名称，示例 `enp2s0` |
| `cycle_time_us` | EtherCAT 主循环周期（微秒） |
| `use_csp_mode` | `true` 使用 CSP 模式，`false` 使用 Profile Position |

## 4. 强化学习接口示例

```python
# 订阅当前位置
ros2 topic echo /motor/actual_position

# 发布目标位置
ros2 topic pub /motor/target_position std_msgs/msg/Int32 "{data: 123456}"

# 启用 RL 写入
ros2 service call /motor/enable std_srvs/srv/SetBool "{data: true}"
```

## 5. 常见问题

- **权限**：EtherCAT 需要原始套接字，可执行文件需要 root 或 `cap_net_raw`  
  `sudo setcap cap_net_raw,cap_net_admin+ep install/soem_ros2_node/lib/soem_ros2_node/soem_motor_node`
- **实时性**：如需更严格实时性能，可将节点置于 `isolcpus` 或结合 `ros2_control`。
- **多电机**：当前示例仅控制从站1，可根据 `motor_t` 结构扩展。

