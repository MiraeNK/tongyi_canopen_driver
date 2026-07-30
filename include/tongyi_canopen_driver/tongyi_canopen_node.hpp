#pragma once

// ─────────────────────────────────────────────────────────────────────────────
// tongyi_canopen_node.hpp
//
// ROS 2 node that drives TongYi Automation IxLII servo drives over SocketCAN
// using the CANopen CiA-402 Profile Velocity (PV) mode.
//
// Key features
// ────────────
//  • Subscribes to /cmd_vel (geometry_msgs/Twist) and converts to per-wheel
//    RPM using differential-drive inverse kinematics.
//  • Publishes /odom (nav_msgs/Odometry) and the odom→base_link TF.
//  • Services: enable, disable, zero, reset_fault.
//  • Software setpoint slew-rate limiter (max_wheel_accel_rpm_per_s).
//  • Forces TPDO3 periodic feedback via SDO so odom is smooth even at low speed.
// ─────────────────────────────────────────────────────────────────────────────

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace tongyi_canopen_driver
{

// ─── Motor configuration (static, loaded from ROS 2 parameters) ──────────────
struct MotorConfig
{
  std::string name;
  uint8_t     node_id{0};
  /// +1 or -1: flips the raw velocity command sent to the drive.
  int         command_sign{1};
  /// +1 or -1: flips the raw velocity feedback from the drive.
  /// Adjust if odometry integrates backwards.
  int         feedback_sign{1};
};

// ─── Motor runtime state (dynamic, updated by the RX thread) ─────────────────
struct MotorState
{
  /// Setpoint in wheel RPM (+ve = robot forward). Set by subscriber / cmd_vel.
  double   target_rpm{0.0};
  /// Slew-rate-limited setpoint actually sent to the drive.
  double   applied_rpm{0.0};
  /// Actual wheel RPM after feedback_sign correction (+ve = robot forward).
  double   actual_rpm{0.0};
  /// Raw 0.1 rpm value from the drive (before sign correction).
  int32_t  actual_raw{0};
  /// CiA-402 statusword.
  uint16_t statusword{0};
  /// TongYi error code (TPDO2).
  uint16_t error_code{0};
  rclcpp::Time last_feedback_time;
};

// ─── Main node class ──────────────────────────────────────────────────────────
class TongYiCanopenNode : public rclcpp::Node
{
public:
  explicit TongYiCanopenNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~TongYiCanopenNode() override;

private:
  // ── SocketCAN ───────────────────────────────────────────────────────────────
  bool open_can_socket();
  void close_can_socket();
  void rx_loop();
  void handle_frame(uint32_t can_id, const std::vector<uint8_t> & data);

  // ── CANopen frame helpers ────────────────────────────────────────────────────
  bool send_frame(uint32_t can_id, const std::vector<uint8_t> & data);
  bool send_nmt_start(const MotorConfig & motor);
  bool send_mode_profile_velocity(const MotorConfig & motor);
  bool send_profile_acceleration(const MotorConfig & motor, uint32_t value);
  bool send_profile_deceleration(const MotorConfig & motor, uint32_t value);
  bool send_controlword(const MotorConfig & motor, uint16_t controlword);
  bool send_target_velocity_raw(const MotorConfig & motor, int32_t velocity_raw);
  bool set_target_rpm(const MotorConfig & motor, MotorState & state, double target_rpm);

  // ── Drive state machines ─────────────────────────────────────────────────────
  void enable_all();
  void disable_all();
  void reset_fault_all();
  void zero_all();

  // ── ROS 2 callbacks ──────────────────────────────────────────────────────────
  void command_timer_cb();
  void status_timer_cb();
  void cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg);

  // ── Unit conversion ──────────────────────────────────────────────────────────
  int32_t rpm_to_raw(double rpm, int command_sign) const;
  double  raw_to_rpm(int32_t raw, int feedback_sign) const;
  static std::string statusword_flags(uint16_t statusword);

  // ── SocketCAN state ───────────────────────────────────────────────────────────
  std::string      can_interface_;
  int              can_socket_{-1};
  std::atomic_bool running_{false};
  std::thread      rx_thread_;

  // ── Motor configs and states ──────────────────────────────────────────────────
  MotorConfig left_;
  MotorConfig right_;
  MotorState  left_state_;
  MotorState  right_state_;
  std::mutex  state_mutex_;

  // ── Parameters ────────────────────────────────────────────────────────────────
  double velocity_unit_raw_per_rpm_{10.0};
  double gear_ratio_{1.0};
  double max_motor_rpm_{200.0};
  double command_timeout_s_{0.5};
  double control_hz_{50.0};
  double max_wheel_accel_rpm_per_s_{0.0};
  double profile_acceleration_rpm_per_s_{0.0};
  bool   auto_enable_{false};
  bool   send_zero_on_start_{true};

  // Differential drive geometry
  double      wheel_radius_{0.079};
  double      wheel_base_{0.600};
  std::string odom_frame_id_{"odom"};
  std::string base_frame_id_{"base_link"};
  bool        publish_tf_{true};

  // ── Odometry integration state ────────────────────────────────────────────────
  double         odom_x_{0.0};
  double         odom_y_{0.0};
  double         odom_theta_{0.0};
  rclcpp::Time   odom_last_time_;
  rclcpp::Time   last_command_time_;

  // ── ROS 2 interfaces ──────────────────────────────────────────────────────────
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr          left_target_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr          right_target_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr pair_target_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr       cmd_vel_sub_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr   left_actual_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr   right_actual_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr    status_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr  odom_pub_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr enable_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr disable_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_fault_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zero_srv_;

  rclcpp::TimerBase::SharedPtr command_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace tongyi_canopen_driver
