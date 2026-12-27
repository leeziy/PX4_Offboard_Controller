# PX4 Offboard 控制模式

节点由 `/ego_ofb_trigger` 驱动，每次调度只发送一个 MAVLink 位置目标消息。
默认 HOVER 目标为 ENU (0, 0, 2) m。收到 `/position_cmd` 的 READY 后进入 PATH。
保持原有里程计和 MAVLink UDP 通道。

`/m_detector/evade_direction` 为非锁存的 `geometry_msgs/Vector3Stamped` 事件。
使用 `odom` ENU 水平向量，控制器归一化后按配置幅值执行。时间戳和里程计
必须使用同一 ROS 时钟。无新鲜有效里程计、零向量、非水平向量及过期指令不会触发。

| 启动参数 | 默认值 | 含义 |
|---|---:|---|
| `evade_acceleration` | 4.0 | 水平加速度幅值，m/s² |
| `evade_duration` | 0.5 | 闪避持续时间，单调时钟秒 |
| `evade_command_timeout` | 0.2 | 方向指令有效期，秒 |
| `evade_odom_timeout` | 0.2 | 入场里程计有效期，秒 |

有效事件在下次调度抢占 HOVER 或 PATH。EVADE 使用 LOCAL_NED，水平仅控制加速度，
Z 和 yaw 锁定进入时的实测高度和航向。期间重复事件不改变方向、不续时。
到期后的首个调度周期恢复原悬停设定点或最新 READY 路径设定点。
从悬停进入时，闪避期间收到的 READY 不改变恢复模式。

调度触发必须持续，停止触发时节点无法发送恢复指令。该控制不包含制动或轨迹重规划，
退出时可能有剩余速度。恢复路径也可能重新接近障碍物。参数为仿真初值，尚未闭环验证。
