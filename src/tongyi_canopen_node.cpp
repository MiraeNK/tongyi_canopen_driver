#include "tongyi_canopen_driver/tongyi_canopen_node.hpp"

#include <algorithm>
#include <cmath>
#include <cerrno>
#include <cstring>
#include <sstream>
#include <stdexcept>

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace tongyi_canopen_driver
{
namespace
{
constexpr uint16_t CW_SHUTDOWN         = 0x0006;
constexpr uint16_t CW_SWITCH_ON        = 0x0007;
constexpr uint16_t CW_ENABLE_OPERATION = 0x000F;
constexpr uint16_t CW_DISABLE_OPERATION = 0x0005;
constexpr uint16_t CW_FAULT_RESET      = 0x0080;

uint16_t le_u16(const std::vector<uint8_t> & data)
{
  if (data.size() < 2) {
    return 0;
  }
  return static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8);
}

int32_t le_i32(const std::vector<uint8_t> & data)
{
  if (data.size() < 4) {
    return 0;
  }
  const uint32_t value =
    static_cast<uint32_t>(data[0]) |
    (static_cast<uint32_t>(data[1]) << 8) |
    (static_cast<uint32_t>(data[2]) << 16) |
    (static_cast<uint32_t>(data[3]) << 24);
  return static_cast<int32_t>(value);
}

std::vector<uint8_t> le_u16_bytes(uint16_t value)
{
  return {
    static_cast<uint8_t>(value & 0xFF),
    static_cast<uint8_t>((value >> 8) & 0xFF)};
}

std::vector<uint8_t> le_i32_bytes(int32_t value)
{
  const uint32_t u = static_cast<uint32_t>(value);
  return {
    static_cast<uint8_t>(u & 0xFF),
    static_cast<uint8_t>((u >> 8) & 0xFF),
    static_cast<uint8_t>((u >> 16) & 0xFF),
    static_cast<uint8_t>((u >> 24) & 0xFF)};
}
}  // namespace

TongYiCanopenNode::TongYiCanopenNode(const rclcpp::NodeOptions & options)
: Node("tongyi_canopen_node", options)
{
  can_interface_ = declare_parameter<std::string>("can_interface", "can0");
  velocity_unit_raw_per_rpm_ = declare_parameter<double>("velocity_unit_raw_per_rpm", 10.0);
  gear_ratio_ = declare_parameter<double>("gear_ratio", 1.0);
  max_motor_rpm_ = declare_parameter<double>("max_motor_rpm", 200.0);
  command_timeout_s_ = declare_parameter<double>("command_timeout_s", 0.5);
  control_hz_ = declare_parameter<double>("control_hz", 50.0);
  max_wheel_accel_rpm_per_s_ = declare_parameter<double>("max_wheel_accel_rpm_per_s", 0.0);
  profile_acceleration_rpm_per_s_ =
    declare_parameter<double>("profile_acceleration_rpm_per_s", 0.0);
  auto_enable_ = declare_parameter<bool>("auto_enable", false);
  send_zero_on_start_ = declare_parameter<bool>("send_zero_on_start", true);

  left_.name = "left";
  left_.node_id = static_cast<uint8_t>(declare_parameter<int>("left.node_id", 11));
  left_.command_sign = declare_parameter<int>("left.command_sign", 1);
  left_.feedback_sign = declare_parameter<int>("left.feedback_sign", 1);

  right_.name = "right";
  right_.node_id = static_cast<uint8_t>(declare_parameter<int>("right.node_id", 10));
  right_.command_sign = declare_parameter<int>("right.command_sign", -1);
  right_.feedback_sign = declare_parameter<int>("right.feedback_sign", -1);

  if (velocity_unit_raw_per_rpm_ <= 0.0) {
    throw std::runtime_error("velocity_unit_raw_per_rpm must be positive");
  }
  if (max_motor_rpm_ <= 0.0) {
    throw std::runtime_error("max_motor_rpm must be positive");
  }
  if (gear_ratio_ <= 0.0) {
    throw std::runtime_error("gear_ratio must be positive");
  }
  if (control_hz_ <= 0.0) {
    throw std::runtime_error("control_hz must be positive");
  }

  wheel_radius_ = declare_parameter<double>("wheel_radius", 0.079);
  wheel_base_   = declare_parameter<double>("wheel_base", 0.600);
  odom_frame_id_ = declare_parameter<std::string>("odom_frame_id", "odom");
  base_frame_id_ = declare_parameter<std::string>("base_frame_id", "base_link");
  publish_tf_   = declare_parameter<bool>("publish_tf", true);

  left_state_.last_feedback_time = now();
  right_state_.last_feedback_time = now();
  last_command_time_ = now();
  odom_last_time_ = now();

  left_actual_pub_ = create_publisher<std_msgs::msg::Float64>("~/left/actual_rpm", 10);
  right_actual_pub_ = create_publisher<std_msgs::msg::Float64>("~/right/actual_rpm", 10);
  status_pub_ = create_publisher<std_msgs::msg::String>("~/status", 10);
  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", 10,
    std::bind(&TongYiCanopenNode::cmd_vel_cb, this, std::placeholders::_1));

  left_target_sub_ = create_subscription<std_msgs::msg::Float64>(
    "~/left/target_rpm", 10,
    [this](const std_msgs::msg::Float64::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      set_target_rpm(left_, left_state_, msg->data);
      last_command_time_ = now();
    });

  right_target_sub_ = create_subscription<std_msgs::msg::Float64>(
    "~/right/target_rpm", 10,
    [this](const std_msgs::msg::Float64::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      set_target_rpm(right_, right_state_, msg->data);
      last_command_time_ = now();
    });

  pair_target_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
    "~/target_rpm", 10,
    [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
      if (msg->data.size() < 2) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "~/target_rpm expects [left_rpm, right_rpm]");
        return;
      }
      std::lock_guard<std::mutex> lock(state_mutex_);
      set_target_rpm(left_, left_state_, msg->data[0]);
      set_target_rpm(right_, right_state_, msg->data[1]);
      last_command_time_ = now();
    });

  enable_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/enable",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      enable_all();
      response->success = true;
      response->message = "Sent TongYi CiA-402 enable sequence";
    });

  disable_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/disable",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      zero_all();
      disable_all();
      response->success = true;
      response->message = "Sent zero velocity and disable operation";
    });

  reset_fault_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/reset_fault",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      zero_all();
      reset_fault_all();
      response->success = true;
      response->message = "Sent manual fault reset pulse. Re-enable manually after root cause is fixed.";
    });

  zero_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/zero",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      zero_all();
      response->success = true;
      response->message = "Sent zero velocity to both drives";
    });

  if (!open_can_socket()) {
    throw std::runtime_error("Failed to open SocketCAN interface " + can_interface_);
  }

  running_.store(true);
  rx_thread_ = std::thread(&TongYiCanopenNode::rx_loop, this);

  // Force TPDO3 (actual velocity) to be sent periodically instead of only on
  // change. Default TongYi behaviour is event-driven, which causes sparse
  // feedback during slow / stop-and-go motion and makes odometry jump.
  // Sequence per drive (pre-operational, via SDO to 0x1802):
  //   disable TPDO3 (COB-ID bit31) → type 0xFF async → event timer ms → enable.
  const int feedback_event_timer_ms =
    static_cast<int>(declare_parameter<int>("feedback_event_timer_ms", 20));
  const auto config_tpdo3_periodic = [&](const MotorConfig & m) {
    const uint32_t cob = 0x380u + m.node_id;
    const uint32_t sdo = 0x600u + m.node_id;
    auto nap = []() { std::this_thread::sleep_for(std::chrono::milliseconds(10)); };
    // 0x1802:01 COB-ID = disable (set bit 31)
    auto d = le_i32_bytes(static_cast<int32_t>(0x80000000u | cob));
    send_frame(sdo, {0x23, 0x02, 0x18, 0x01, d[0], d[1], d[2], d[3]}); nap();
    // 0x1802:02 transmission type = 0xFF (asynchronous, event-timer driven)
    send_frame(sdo, {0x2F, 0x02, 0x18, 0x02, 0xFF, 0x00, 0x00, 0x00}); nap();
    // 0x1802:05 event timer (ms)
    auto t = le_u16_bytes(static_cast<uint16_t>(feedback_event_timer_ms));
    send_frame(sdo, {0x2B, 0x02, 0x18, 0x05, t[0], t[1], 0x00, 0x00}); nap();
    // 0x1802:01 COB-ID = re-enable (clear bit 31)
    auto e = le_i32_bytes(static_cast<int32_t>(cob));
    send_frame(sdo, {0x23, 0x02, 0x18, 0x01, e[0], e[1], e[2], e[3]}); nap();
  };
  config_tpdo3_periodic(left_);
  config_tpdo3_periodic(right_);

  send_nmt_start(left_);
  send_nmt_start(right_);
  send_mode_profile_velocity(left_);
  send_mode_profile_velocity(right_);

  if (send_zero_on_start_) {
    zero_all();
  }
  if (auto_enable_) {
    enable_all();
  }

  const auto command_period = std::chrono::duration<double>(1.0 / control_hz_);
  command_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(command_period),
    std::bind(&TongYiCanopenNode::command_timer_cb, this));

  status_timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&TongYiCanopenNode::status_timer_cb, this));

  RCLCPP_WARN(get_logger(),
    "TongYi direct hardware test node started. Default max_motor_rpm=%.1f. "
    "Use very small RPM first and keep wheels off ground.",
    max_motor_rpm_);
}

TongYiCanopenNode::~TongYiCanopenNode()
{
  try {
    zero_all();
    disable_all();
  } catch (...) {
  }
  running_.store(false);
  if (rx_thread_.joinable()) {
    rx_thread_.join();
  }
  close_can_socket();
}

bool TongYiCanopenNode::open_can_socket()
{
  can_socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (can_socket_ < 0) {
    RCLCPP_ERROR(get_logger(), "socket(PF_CAN) failed: %s", std::strerror(errno));
    return false;
  }

  struct ifreq ifr;
  std::memset(&ifr, 0, sizeof(ifr));
  std::strncpy(ifr.ifr_name, can_interface_.c_str(), IFNAMSIZ - 1);

  if (ioctl(can_socket_, SIOCGIFINDEX, &ifr) < 0) {
    RCLCPP_ERROR(get_logger(), "ioctl(SIOCGIFINDEX) failed for %s: %s",
      can_interface_.c_str(), std::strerror(errno));
    close_can_socket();
    return false;
  }

  sockaddr_can addr;
  std::memset(&addr, 0, sizeof(addr));
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (bind(can_socket_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
    RCLCPP_ERROR(get_logger(), "bind(%s) failed: %s", can_interface_.c_str(), std::strerror(errno));
    close_can_socket();
    return false;
  }

  const int flags = fcntl(can_socket_, F_GETFL, 0);
  if (flags >= 0) {
    fcntl(can_socket_, F_SETFL, flags | O_NONBLOCK);
  }

  return true;
}

void TongYiCanopenNode::close_can_socket()
{
  if (can_socket_ >= 0) {
    close(can_socket_);
    can_socket_ = -1;
  }
}

void TongYiCanopenNode::rx_loop()
{
  while (running_.load()) {
    can_frame frame;
    const auto nbytes = read(can_socket_, &frame, sizeof(frame));
    if (nbytes == static_cast<ssize_t>(sizeof(frame))) {
      const uint32_t can_id = frame.can_id & CAN_SFF_MASK;
      std::vector<uint8_t> data(frame.data, frame.data + frame.can_dlc);
      handle_frame(can_id, data);
    } else {
      if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "CAN read error: %s", std::strerror(errno));
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
}

void TongYiCanopenNode::handle_frame(uint32_t can_id, const std::vector<uint8_t> & data)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  const auto update_motor = [&](const MotorConfig & motor, MotorState & state) {
    const uint32_t tpdo1 = 0x180 + motor.node_id;
    const uint32_t tpdo2 = 0x280 + motor.node_id;
    const uint32_t tpdo3 = 0x380 + motor.node_id;

    if (can_id == tpdo1) {
      state.statusword = le_u16(data);
      state.last_feedback_time = now();
    } else if (can_id == tpdo2) {
      state.error_code = le_u16(data);
      state.last_feedback_time = now();
    } else if (can_id == tpdo3) {
      state.actual_raw = le_i32(data);
      state.actual_rpm = raw_to_rpm(state.actual_raw, motor.feedback_sign);
      state.last_feedback_time = now();
    }
  };

  update_motor(left_, left_state_);
  update_motor(right_, right_state_);
}

bool TongYiCanopenNode::send_frame(uint32_t can_id, const std::vector<uint8_t> & data)
{
  if (can_socket_ < 0) {
    return false;
  }
  if (data.size() > 8) {
    RCLCPP_ERROR(get_logger(), "CAN frame data too long: %zu", data.size());
    return false;
  }

  can_frame frame;
  std::memset(&frame, 0, sizeof(frame));
  frame.can_id = can_id;
  frame.can_dlc = static_cast<__u8>(data.size());
  std::copy(data.begin(), data.end(), frame.data);

  const auto nbytes = write(can_socket_, &frame, sizeof(frame));
  if (nbytes != static_cast<ssize_t>(sizeof(frame))) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
      "CAN write failed id=0x%03X: %s", can_id, std::strerror(errno));
    return false;
  }
  return true;
}

bool TongYiCanopenNode::send_nmt_start(const MotorConfig & motor)
{
  return send_frame(0x000, {0x01, motor.node_id});
}

bool TongYiCanopenNode::send_mode_profile_velocity(const MotorConfig & motor)
{
  // SDO write: object 0x6060 sub 0 = 3 (Profile Velocity mode).
  // Manual equivalent:
  //   node 10: cansend can0 60A#2F60600003000000
  //   node 11: cansend can0 60B#2F60600003000000
  return send_frame(
    0x600 + motor.node_id,
    {0x2F, 0x60, 0x60, 0x00, 0x03, 0x00, 0x00, 0x00});
}

bool TongYiCanopenNode::send_profile_acceleration(const MotorConfig & motor, uint32_t value)
{
  // SDO write: object 0x6083 sub 0 = Profile acceleration (UINT32).
  const auto b = le_i32_bytes(static_cast<int32_t>(value));
  return send_frame(
    0x600 + motor.node_id,
    {0x23, 0x83, 0x60, 0x00, b[0], b[1], b[2], b[3]});
}

bool TongYiCanopenNode::send_profile_deceleration(const MotorConfig & motor, uint32_t value)
{
  // SDO write: object 0x6084 sub 0 = Profile deceleration (UINT32).
  const auto b = le_i32_bytes(static_cast<int32_t>(value));
  return send_frame(
    0x600 + motor.node_id,
    {0x23, 0x84, 0x60, 0x00, b[0], b[1], b[2], b[3]});
}

bool TongYiCanopenNode::send_controlword(const MotorConfig & motor, uint16_t controlword)
{
  // SDO write: object 0x6040 sub 0 = CiA-402 controlword.
  const auto b = le_u16_bytes(controlword);
  return send_frame(
    0x600 + motor.node_id,
    {0x2B, 0x40, 0x60, 0x00, b[0], b[1], 0x00, 0x00});
}

bool TongYiCanopenNode::send_target_velocity_raw(const MotorConfig & motor, int32_t velocity_raw)
{
  // SDO write: object 0x60FF sub 0 = Target velocity (INT32, unit 0.1 rpm).
  // Example for +10 rpm: 23 FF 60 00 64 00 00 00
  const auto b = le_i32_bytes(velocity_raw);
  return send_frame(
    0x600 + motor.node_id,
    {0x23, 0xFF, 0x60, 0x00, b[0], b[1], b[2], b[3]});
}

bool TongYiCanopenNode::set_target_rpm(
  const MotorConfig &, MotorState & state, double target_rpm)
{
  // target_rpm is wheel rpm; limit is on the motor side, so divide by gear_ratio.
  const double max_wheel_rpm = max_motor_rpm_ / gear_ratio_;
  const double clamped = std::clamp(target_rpm, -max_wheel_rpm, max_wheel_rpm);
  if (std::abs(clamped - target_rpm) > 1e-9) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "Target wheel RPM %.3f clamped to %.3f (motor limit %.1f / gear %.3f)",
      target_rpm, clamped, max_motor_rpm_, gear_ratio_);
  }
  state.target_rpm = clamped;
  return true;
}

void TongYiCanopenNode::enable_all()
{
  send_nmt_start(left_);
  send_nmt_start(right_);
  send_mode_profile_velocity(left_);
  send_mode_profile_velocity(right_);

  // Write identical internal ramp to both drives to prevent startup veer.
  if (profile_acceleration_rpm_per_s_ > 0.0) {
    const uint32_t raw = static_cast<uint32_t>(
      std::llround(profile_acceleration_rpm_per_s_ * velocity_unit_raw_per_rpm_));
    send_profile_acceleration(left_, raw);
    send_profile_acceleration(right_, raw);
    send_profile_deceleration(left_, raw);
    send_profile_deceleration(right_, raw);
  }

  // CiA-402 state machine: Shutdown → Switch On → Enable Operation
  send_controlword(left_, CW_SHUTDOWN);
  send_controlword(right_, CW_SHUTDOWN);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  send_controlword(left_, CW_SWITCH_ON);
  send_controlword(right_, CW_SWITCH_ON);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  send_controlword(left_, CW_ENABLE_OPERATION);
  send_controlword(right_, CW_ENABLE_OPERATION);
}

void TongYiCanopenNode::disable_all()
{
  // Strong disable: zero → switch on → shutdown → disable voltage.
  // More reliable than only sending 0x0005 on some TongYi firmware versions.
  send_target_velocity_raw(left_, 0);
  send_target_velocity_raw(right_, 0);

  send_controlword(left_, 0x0007);
  send_controlword(right_, 0x0007);

  send_controlword(left_, 0x0006);
  send_controlword(right_, 0x0006);

  send_controlword(left_, 0x0000);
  send_controlword(right_, 0x0000);
}

void TongYiCanopenNode::reset_fault_all()
{
  send_controlword(left_, CW_FAULT_RESET);
  send_controlword(right_, CW_FAULT_RESET);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  send_controlword(left_, CW_SHUTDOWN);
  send_controlword(right_, CW_SHUTDOWN);
}

void TongYiCanopenNode::zero_all()
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    left_state_.target_rpm  = 0.0;
    right_state_.target_rpm = 0.0;
    left_state_.applied_rpm  = 0.0;
    right_state_.applied_rpm = 0.0;
    last_command_time_ = now();
  }
  send_target_velocity_raw(left_, 0);
  send_target_velocity_raw(right_, 0);
}

void TongYiCanopenNode::cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  const double v     = msg->linear.x;
  const double omega = msg->angular.z;

  // Differential drive inverse kinematics
  const double v_l = v - omega * wheel_base_ / 2.0;
  const double v_r = v + omega * wheel_base_ / 2.0;
  const double rpm_l = v_l / wheel_radius_ * 60.0 / (2.0 * M_PI);
  const double rpm_r = v_r / wheel_radius_ * 60.0 / (2.0 * M_PI);

  std::lock_guard<std::mutex> lock(state_mutex_);
  set_target_rpm(left_,  left_state_,  rpm_l);
  set_target_rpm(right_, right_state_, rpm_r);
  last_command_time_ = now();
}

void TongYiCanopenNode::command_timer_cb()
{
  MotorState left_copy;
  MotorState right_copy;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);

    // Command timeout safety: zero motors if no command arrived recently.
    const double age = (now() - last_command_time_).seconds();
    if (age > command_timeout_s_) {
      left_state_.target_rpm  = 0.0;
      right_state_.target_rpm = 0.0;
    }

    // Symmetric setpoint slew so both drives ramp identically (no startup veer).
    if (max_wheel_accel_rpm_per_s_ > 0.0) {
      const double max_step = max_wheel_accel_rpm_per_s_ / control_hz_;
      left_state_.applied_rpm +=
        std::clamp(left_state_.target_rpm - left_state_.applied_rpm, -max_step, max_step);
      right_state_.applied_rpm +=
        std::clamp(right_state_.target_rpm - right_state_.applied_rpm, -max_step, max_step);
    } else {
      left_state_.applied_rpm  = left_state_.target_rpm;
      right_state_.applied_rpm = right_state_.target_rpm;
    }

    left_copy  = left_state_;
    right_copy = right_state_;
  }

  send_target_velocity_raw(left_,  rpm_to_raw(left_copy.applied_rpm,  left_.command_sign));
  send_target_velocity_raw(right_, rpm_to_raw(right_copy.applied_rpm, right_.command_sign));

  // ── Odometry from encoder feedback ────────────────────────────────────────
  // actual_rpm is sign-corrected: positive = robot forward for both wheels.
  const double v_l = -left_copy.actual_rpm  * wheel_radius_ * 2.0 * M_PI / 60.0;
  const double v_r = -right_copy.actual_rpm * wheel_radius_ * 2.0 * M_PI / 60.0;
  const double v     = (v_l + v_r) / 2.0;
  // REP-103: CCW (positive yaw) when v_r > v_l.
  const double omega = (v_r - v_l) / wheel_base_;

  const auto now_t = now();
  const double dt = (now_t - odom_last_time_).seconds();
  odom_last_time_ = now_t;

  if (dt > 0.0 && dt < 1.0) {
    odom_x_     += v * std::cos(odom_theta_) * dt;
    odom_y_     += v * std::sin(odom_theta_) * dt;
    odom_theta_ += omega * dt;
  }

  // Publish /odom
  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp    = now_t;
  odom_msg.header.frame_id = odom_frame_id_;
  odom_msg.child_frame_id  = base_frame_id_;
  odom_msg.pose.pose.position.x = odom_x_;
  odom_msg.pose.pose.position.y = odom_y_;
  odom_msg.pose.pose.orientation.z = std::sin(odom_theta_ / 2.0);
  odom_msg.pose.pose.orientation.w = std::cos(odom_theta_ / 2.0);
  odom_msg.twist.twist.linear.x  = v;
  odom_msg.twist.twist.angular.z = omega;
  odom_pub_->publish(odom_msg);

  // Publish TF odom → base_link
  if (publish_tf_) {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp    = now_t;
    tf_msg.header.frame_id = odom_frame_id_;
    tf_msg.child_frame_id  = base_frame_id_;
    tf_msg.transform.translation.x = odom_x_;
    tf_msg.transform.translation.y = odom_y_;
    tf_msg.transform.rotation.z = std::sin(odom_theta_ / 2.0);
    tf_msg.transform.rotation.w = std::cos(odom_theta_ / 2.0);
    tf_broadcaster_->sendTransform(tf_msg);
  }
}

void TongYiCanopenNode::status_timer_cb()
{
  MotorState left_copy;
  MotorState right_copy;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    left_copy  = left_state_;
    right_copy = right_state_;
  }

  std_msgs::msg::Float64 left_msg;
  left_msg.data = left_copy.actual_rpm;
  left_actual_pub_->publish(left_msg);

  std_msgs::msg::Float64 right_msg;
  right_msg.data = right_copy.actual_rpm;
  right_actual_pub_->publish(right_msg);

  std::ostringstream oss;
  oss << "left: target=" << left_copy.target_rpm
      << " rpm, actual=" << left_copy.actual_rpm
      << " rpm, raw=" << left_copy.actual_raw
      << ", status=0x" << std::hex << left_copy.statusword << std::dec
      << " [" << statusword_flags(left_copy.statusword) << "]"
      << ", error=0x" << std::hex << left_copy.error_code << std::dec
      << " | right: target=" << right_copy.target_rpm
      << " rpm, actual=" << right_copy.actual_rpm
      << " rpm, raw=" << right_copy.actual_raw
      << ", status=0x" << std::hex << right_copy.statusword << std::dec
      << " [" << statusword_flags(right_copy.statusword) << "]"
      << ", error=0x" << std::hex << right_copy.error_code << std::dec;

  std_msgs::msg::String status_msg;
  status_msg.data = oss.str();
  status_pub_->publish(status_msg);
}

int32_t TongYiCanopenNode::rpm_to_raw(double rpm, int command_sign) const
{
  // rpm is wheel rpm; motor spins gear_ratio times faster.
  const double motor_rpm = rpm * gear_ratio_ * static_cast<double>(command_sign);
  return static_cast<int32_t>(std::llround(motor_rpm * velocity_unit_raw_per_rpm_));
}

double TongYiCanopenNode::raw_to_rpm(int32_t raw, int feedback_sign) const
{
  // raw is motor side (0.1 rpm unit); divide by gear_ratio to get wheel rpm.
  const double motor_rpm = static_cast<double>(raw) / velocity_unit_raw_per_rpm_;
  const double wheel_rpm = motor_rpm / gear_ratio_;
  return wheel_rpm * static_cast<double>(feedback_sign);
}

std::string TongYiCanopenNode::statusword_flags(uint16_t statusword)
{
  std::vector<std::string> flags;
  if (statusword & (1u << 0)) { flags.emplace_back("ready_to_switch_on"); }
  if (statusword & (1u << 1)) { flags.emplace_back("switched_on"); }
  if (statusword & (1u << 2)) { flags.emplace_back("operation_enabled"); }
  if (statusword & (1u << 3)) { flags.emplace_back("fault"); }
  if (statusword & (1u << 5)) { flags.emplace_back("quick_stop"); }
  if (statusword & (1u << 6)) { flags.emplace_back("switch_on_disabled"); }
  if (statusword & (1u << 7)) { flags.emplace_back("warning"); }
  if (flags.empty()) {
    return "none";
  }
  std::ostringstream oss;
  for (size_t i = 0; i < flags.size(); ++i) {
    if (i > 0) { oss << ","; }
    oss << flags[i];
  }
  return oss.str();
}

}  // namespace tongyi_canopen_driver

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<tongyi_canopen_driver::TongYiCanopenNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("tongyi_canopen_node"), "%s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
