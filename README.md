# PX4 Offboard 控制模式

## leeziy_DedicatedThread

运行 `roslaunch px4_offboard_controller px4.launch` 即可启动，无需 ROS_Scheduler。
控制线程 `ego_offboard` 使用独立回调队列和 20 ms 的 `ros::Timer`，按 ROS 时间以 50 Hz 调度。
每次执行回调发送一个 MAVLink 位置目标消息，有新里程计时再发送里程计。
启用 `/use_sim_time` 时需要 `/clock`。仿真时间暂停期间定时器停止产生新回调，
闪避持续时间和接收超时仍按单调时钟计算。追踪标记为 `0x11111270` 和 `0x11111271`。

## 控制行为

默认 HOVER 目标为 ENU (0, 0, 2) m。收到 `/position_cmd` 的 READY 后进入 PATH。
保持原有里程计和 MAVLink UDP 通道。

`/m_detector/evade_direction` 为非锁存的 `geometry_msgs/Vector3Stamped` 事件。
两种模式均接收 `odom` ENU 水平向量。时间戳和里程计
必须使用同一 ROS 时钟。无新鲜有效里程计、零向量、非水平向量及过期指令不会触发。

默认按消息方向水平闪避。使用以下命令切换为固定上升闪避。

```bash
roslaunch px4_offboard_controller px4.launch evade_upward:=true
```

| 启动参数 | px4.launch 默认值 | 含义 |
|---|---:|---|
| `evade_upward` | false | true 固定上升，false 按消息方向水平闪避 |
| `evade_acceleration` | 10.0 | 闪避加速度幅值，m/s² |
| `evade_duration` | 0.3 | 闪避持续时间，单调时钟秒 |
| `evade_command_timeout` | 0.2 | 方向指令有效期，秒 |
| `evade_odom_timeout` | 0.2 | 入场里程计有效期，秒 |

首次闪避无需等待。每次成功进入 EVADE 时开始计时，按单调时钟计算，两次进入至少间隔 5 秒。
冷却包含闪避动作本身。期间收到的方向指令直接丢弃，不延长冷却，也不会在期满后补执行。
满 5 秒后可接收新的有效指令。未通过校验的指令不会启动冷却。

有效事件在下次调度抢占 HOVER 或 PATH。EVADE 使用 LOCAL_NED。

- 水平模式归一化消息方向，水平仅控制加速度，Z 和 yaw 锁定进入时的实测高度和航向。
- 上升模式将有效消息作为触发信号，沿用悬停或最新路径的 XY 和航向指令。
  Z 轴忽略位置和速度，开环发送 `afz = -evade_acceleration`。

期间重复事件不改变方向、不续时。
到期后的首个调度周期恢复原悬停设定点或最新 READY 路径设定点。
从悬停进入时，闪避期间收到的 READY 不改变恢复模式。

定时器暂停时，恢复指令须等到下一次控制回调才能发送。该控制不包含制动或轨迹重规划，
退出时可能有剩余速度。恢复路径也可能重新接近障碍物。参数为仿真初值，尚未闭环验证。
