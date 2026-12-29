// 订阅线程只更新缓存，调度线程统一编码并通过同一 UDP socket 发送 MAVLink 2。
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <Eigen/Geometry>
#include <mavlink/v2.0/common/mavlink.h>

#include <arpa/inet.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <mutex>
#include <string>

namespace
{
class TraceMarkerScope
{
public:
  explicit TraceMarkerScope(int start) : start_(start) { syscall(SYS_kill, start_, 0); }
  ~TraceMarkerScope() { syscall(SYS_kill, start_ + 1, 0); }

  TraceMarkerScope(const TraceMarkerScope&) = delete;
  TraceMarkerScope& operator=(const TraceMarkerScope&) = delete;

private:
  const int start_;
};
}  // namespace

class OffboardControl
{
  using Command = quadrotor_msgs::PositionCommand;
  using Odom = nav_msgs::Odometry;
  using Direction = geometry_msgs::Vector3Stamped;
  enum class ControlMode { HOVER, PATH, EVADE };
  using Clock = std::chrono::steady_clock;

public:
  ~OffboardControl()
  {
    if (socket_ >= 0)
      close(socket_);
  }

  bool init(ros::CallbackQueue& queue)
  {
    ros::NodeHandle params("~");
    evade_upward_ = params.param("evade_upward", false);
    acceleration_ = params.param("evade_acceleration", 4.);
    duration_ = params.param("evade_duration", .5);
    command_timeout_ = params.param("evade_command_timeout", .2);
    odom_timeout_ = params.param("evade_odom_timeout", .2);
    if (!(acceleration_ > 0 && duration_ > 0 && command_timeout_ > 0 && odom_timeout_ > 0)
        || !std::isfinite(acceleration_ + duration_ + command_timeout_ + odom_timeout_))
    {
      ROS_FATAL("Invalid evasion parameters");
      return false;
    }
    sockaddr_in local{};
    if (!readAddress(params, "udp_local", 14554, local) ||
        !readAddress(params, "udp_remote", 14553, remote_))
      return false;

    source_system_ = params.param("mav_source_system", 245);
    source_component_ = params.param("mav_source_component", 190);
    target_system_ = params.param("mav_target_system", 1);
    target_component_ = params.param("mav_target_component", 1);
    if (source_system_ < 1 || source_system_ > 255 ||
        source_component_ < 1 || source_component_ > 255 ||
        target_system_ < 0 || target_system_ > 255 ||
        target_component_ < 0 || target_component_ > 255)
    {
      ROS_FATAL("Invalid MAVLink source (1-255) or target (0-255) ID");
      return false;
    }

    socket_ = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (socket_ < 0 || bind(socket_, reinterpret_cast<sockaddr*>(&local), sizeof(local)) < 0)
    {
      ROS_FATAL("Cannot open or bind UDP socket: %s", std::strerror(errno));
      return false;
    }

    // 首次收到 READY 前使用 ENU 悬停指令，其他字段默认为零。
    active_cmd_.position.z = 2.0;
    const auto topic = params.param<std::string>("odom_topic", "/Odometry");
    position_sub_ = nh_.subscribe("/position_cmd", 1, &OffboardControl::positionCmdCb, this);
    odom_sub_ = nh_.subscribe(topic, 1, &OffboardControl::odometryCb, this);
    direction_sub_ = nh_.subscribe("/m_detector/evade_direction", 1,
                                   &OffboardControl::directionCb, this, ros::TransportHints().tcpNoDelay());
    ros::NodeHandle offboard(nh_, "ego_offboard");
    offboard.setCallbackQueue(&queue);
    timer_ = offboard.createTimer(ros::Duration(0.02), &OffboardControl::timerCb, this);
    ROS_INFO("PX4_Offboard_Controller: MAVLink 2 UDP port %u -> %s:%u, odometry %s",
             ntohs(local.sin_port), inet_ntoa(remote_.sin_addr), ntohs(remote_.sin_port),
             odom_sub_.getTopic().c_str());
    return true;
  }

private:
  ros::NodeHandle nh_;
  ros::Subscriber position_sub_, odom_sub_, direction_sub_;
  ros::Timer timer_;
  int socket_ = -1;
  sockaddr_in remote_{};
  int source_system_, source_component_, target_system_, target_component_;
  const Clock::time_point start_ = Clock::now();

  std::mutex mutex_;
  Command::ConstPtr pending_cmd_;
  Odom::ConstPtr pending_odom_;
  Direction::ConstPtr pending_direction_;
  Clock::time_point direction_received_, odom_received_;
  Clock::time_point cooldown_until_ = Clock::time_point::min();
  bool evade_upward_ = false;
  double acceleration_, duration_, command_timeout_, odom_timeout_;

  // The timer thread owns the mode and both setpoints. Keep the base command
  // separate so path updates cannot overwrite a locked evasion command.
  ControlMode mode_ = ControlMode::HOVER, resume_ = ControlMode::HOVER;
  Command active_cmd_;
  Odom::ConstPtr latest_odom_;
  Clock::time_point evade_start_;
  ros::Time last_direction_stamp_;
  double locked_z_ = 0, locked_yaw_ = 0, ax_ = 0, ay_ = 0;

  static bool readAddress(ros::NodeHandle& params, const std::string& prefix,
                          int default_port, sockaddr_in& addr)
  {
    const auto host = params.param<std::string>(prefix + "_host", "127.0.0.1");
    const int port = params.param(prefix + "_port", default_port);
    addr.sin_family = AF_INET;
    if (port < 1 || port > 65535 || inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1)
    {
      ROS_FATAL("Invalid %s IPv4 address or port: %s:%d", prefix.c_str(), host.c_str(), port);
      return false;
    }
    addr.sin_port = htons(port);
    return true;
  }

  void positionCmdCb(const Command::ConstPtr& msg)
  {
    if (msg->trajectory_flag != Command::TRAJECTORY_STATUS_READY) return;
    std::lock_guard<std::mutex> lock(mutex_);
    pending_cmd_ = msg;
  }

  void odometryCb(const Odom::ConstPtr& msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_odom_ = msg;
    odom_received_ = Clock::now();
  }

  void directionCb(const Direction::ConstPtr& msg)
  {
    const auto received = Clock::now();
    const auto& d = msg->vector;
    const double length = std::hypot(d.x, d.y);
    if (msg->header.frame_id != "odom" || msg->header.stamp.isZero() ||
        !std::isfinite(length) || length < 1e-6 || !std::isfinite(d.z) || std::abs(d.z) > 1e-6)
      return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (received < cooldown_until_) return;
    pending_direction_ = msg;
    direction_received_ = received;
  }

  void beginEvasion(const Direction& direction, Clock::time_point now,
                    Clock::time_point received, Clock::time_point odom_received)
  {
    if (!latest_odom_ || latest_odom_->header.frame_id != "odom" ||
        latest_odom_->header.stamp.isZero() || direction.header.stamp <= last_direction_stamp_)
      return;
    const auto stamp = ros::Time::now();
    const double age = (stamp - direction.header.stamp).toSec();
    const double odom_age = (stamp - latest_odom_->header.stamp).toSec();
    if (age < 0 || age > command_timeout_ || odom_age < 0 || odom_age > odom_timeout_ ||
        std::chrono::duration<double>(now - received).count() > command_timeout_ ||
        std::chrono::duration<double>(now - odom_received).count() > odom_timeout_)
      return;

    const auto& pose = latest_odom_->pose.pose;
    const auto& q = pose.orientation;
    Eigen::Quaterniond attitude(q.w, q.x, q.y, q.z);
    if (!std::isfinite(pose.position.z) || !std::isfinite(attitude.squaredNorm()) ||
        attitude.squaredNorm() < 1e-12) return;
    if (!evade_upward_)
    {
      const auto rotation = attitude.normalized().toRotationMatrix();
      locked_yaw_ = std::atan2(rotation(1, 0), rotation(0, 0));
      locked_z_ = pose.position.z;
      const auto& d = direction.vector;
      const double length = std::hypot(d.x, d.y);
      ax_ = acceleration_ * (d.x / length);
      ay_ = acceleration_ * (d.y / length);
    }
    last_direction_stamp_ = direction.header.stamp;
    resume_ = mode_;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      mode_ = ControlMode::EVADE;
      evade_start_ = Clock::now();
      cooldown_until_ = evade_start_ + std::chrono::seconds(5);
      // Discard any direction queued while this entry was being validated.
      pending_direction_.reset();
    }
    if (evade_upward_)
      ROS_INFO("EVADE: upward acceleration %.2f m/s^2", acceleration_);
    else
      ROS_INFO("EVADE: ENU acceleration (%.2f, %.2f), altitude %.2f, yaw %.2f",
               ax_, ay_, locked_z_, locked_yaw_);
  }

  void sendPacket(const mavlink_message_t& msg)
  {
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    const auto len = mavlink_msg_to_send_buffer(buffer, &msg);
    if (sendto(socket_, buffer, len, MSG_DONTWAIT,
               reinterpret_cast<const sockaddr*>(&remote_), sizeof(remote_)) < 0)
    {
      const int error = errno;
      ROS_WARN_THROTTLE(1.0, "MAVLink message %u send failed: %s",
                        static_cast<unsigned>(msg.msgid), std::strerror(error));
    }
  }

  void sendSetpointLocalNED()
  {
    const auto& pc = active_cmd_;
    mavlink_set_position_target_local_ned_t sp{};
    sp.time_boot_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now() - start_).count();
    sp.target_system = target_system_;
    sp.target_component = target_component_;
    sp.coordinate_frame = MAV_FRAME_LOCAL_NED;
    if (mode_ == ControlMode::EVADE && !evade_upward_)
    {
      // Only horizontal acceleration, absolute altitude and yaw are controlled.
      sp.type_mask = POSITION_TARGET_TYPEMASK_X_IGNORE | POSITION_TARGET_TYPEMASK_Y_IGNORE |
                     POSITION_TARGET_TYPEMASK_VX_IGNORE | POSITION_TARGET_TYPEMASK_VY_IGNORE |
                     POSITION_TARGET_TYPEMASK_VZ_IGNORE | POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                     POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE;
      sp.z = -locked_z_;
      sp.afx = ay_;
      sp.afy = ax_;
      sp.yaw = std::remainder(M_PI_2 - locked_yaw_, 2.0 * M_PI);
    }
    else
    {
      sp.type_mask = 0;
      // 世界坐标 ENU -> NED
      sp.x = pc.position.y;
      sp.y = pc.position.x;
      sp.z = -pc.position.z;
      sp.vx = pc.velocity.y;
      sp.vy = pc.velocity.x;
      sp.vz = -pc.velocity.z;
      sp.afx = pc.acceleration.y;
      sp.afy = pc.acceleration.x;
      sp.afz = -pc.acceleration.z;
      sp.yaw = std::remainder(M_PI_2 - pc.yaw, 2.0 * M_PI);
      sp.yaw_rate = -pc.yaw_dot;
      if (mode_ == ControlMode::EVADE)
      {
        // 保留悬停或路径的平面与航向指令，NED 向上加速度为负。
        sp.type_mask = POSITION_TARGET_TYPEMASK_Z_IGNORE | POSITION_TARGET_TYPEMASK_VZ_IGNORE;
        sp.afz = -acceleration_;
      }
    }

    mavlink_message_t msg{};
    mavlink_msg_set_position_target_local_ned_encode(source_system_, source_component_, &msg, &sp);
    sendPacket(msg);
  }

  void sendOdometry(const Odom& odom)
  {
    const auto& pose = odom.pose.pose;
    const auto& twist = odom.twist.twist;
    const auto& q = pose.orientation;
    Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
    if (!orientation.coeffs().allFinite() || orientation.squaredNorm() < 1e-24)
    {
      ROS_WARN_THROTTLE(1.0, "Skipping odometry with invalid quaternion");
      return;
    }

    // R_NED_FRD = R_NED_ENU * R_ENU_FLU * R_FLU_FRD
    const Eigen::Matrix3d ned_enu = (Eigen::Matrix3d() << 0, 1, 0, 1, 0, 0, 0, 0, -1).finished();
    const Eigen::DiagonalMatrix<double, 3> flu_frd(1, -1, -1);
    Eigen::Quaterniond attitude(ned_enu * orientation.normalized().toRotationMatrix() * flu_frd);
    attitude.normalize();

    mavlink_odometry_t data{};
    data.time_usec = (odom.header.stamp.isZero() ? ros::WallTime::now().toNSec()
                                                 : odom.header.stamp.toNSec()) / 1000;
    data.frame_id = MAV_FRAME_LOCAL_NED;
    data.child_frame_id = MAV_FRAME_BODY_FRD;
    data.x = pose.position.y;
    data.y = pose.position.x;
    data.z = -pose.position.z;
    data.q[0] = attitude.w();
    data.q[1] = attitude.x();
    data.q[2] = attitude.y();
    data.q[3] = attitude.z();
    // FAST-LIO 的 twist 已经在机体系中，只需 FLU -> FRD。
    data.vx = twist.linear.x;
    data.vy = -twist.linear.y;
    data.vz = -twist.linear.z;
    data.rollspeed = twist.angular.x;
    data.pitchspeed = -twist.angular.y;
    data.yawspeed = -twist.angular.z;
    for (int i = 0; i < 21; ++i)
    {
      data.pose_covariance[i] = std::numeric_limits<float>::quiet_NaN();
      data.velocity_covariance[i] = std::numeric_limits<float>::quiet_NaN();
    }
    data.estimator_type = MAV_ESTIMATOR_TYPE_VISION;

    mavlink_message_t msg{};
    mavlink_msg_odometry_encode(source_system_, source_component_, &msg, &data);
    sendPacket(msg);
  }

  void timerCb(const ros::TimerEvent&)
  {
    TraceMarkerScope trace_marker{0x11111270};
    Command::ConstPtr cmd;
    Odom::ConstPtr odom;
    Direction::ConstPtr direction;
    Clock::time_point received, odom_received;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pending_cmd_.swap(cmd);
      pending_odom_.swap(odom);
      pending_direction_.swap(direction);
      received = direction_received_;
      odom_received = odom_received_;
    }

    const auto now = Clock::now();
    if (odom)
    {
      if (latest_odom_ && odom->header.stamp < latest_odom_->header.stamp)
        last_direction_stamp_ = ros::Time();  // Simulation clock reset.
      latest_odom_ = odom;
    }

    const bool was_evading = mode_ == ControlMode::EVADE;
    if (was_evading)
    {
      // Only refresh an existing path. A READY received during a hover dodge
      // must not replace the saved hover setpoint, even on the exit tick.
      if (resume_ == ControlMode::PATH && cmd) active_cmd_ = *cmd;
      if (std::chrono::duration<double>(now - evade_start_).count() >= duration_)
      {
        mode_ = resume_;
        ROS_INFO("EVADE complete, resuming %s", mode_ == ControlMode::PATH ? "PATH" : "HOVER");
      }
      if (direction && std::chrono::duration<double>(received - evade_start_).count() < duration_)
        direction.reset();
    }
    if (mode_ != ControlMode::EVADE && direction)
      beginEvasion(*direction, now, received, odom_received);
    if (!was_evading && cmd && (mode_ != ControlMode::EVADE || resume_ == ControlMode::PATH))
    {
      active_cmd_ = *cmd;
      if (mode_ != ControlMode::EVADE) mode_ = ControlMode::PATH;
    }

    sendSetpointLocalNED();
    if (odom)
      sendOdometry(*odom);
  }
};

int main(int argc, char** argv)
{
  pthread_setname_np(pthread_self(), "offboard_ros");
  ros::init(argc, argv, "PX4_Offboard_Controller");
  ros::CallbackQueue queue;
  OffboardControl node;
  if (!node.init(queue))
    return 1;

  ros::AsyncSpinner subscriber_spinner(1);
  subscriber_spinner.start();
  ros::AsyncSpinner offboard_spinner(1, &queue);
  pthread_setname_np(pthread_self(), "ego_offboard");
  offboard_spinner.start();
  pthread_setname_np(pthread_self(), "offboard_ros");

  ros::waitForShutdown();
  offboard_spinner.stop();
  subscriber_spinner.stop();
  return 0;
}
