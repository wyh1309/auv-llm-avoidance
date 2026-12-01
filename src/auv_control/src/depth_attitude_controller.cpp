#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/wrench.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "auv_control/pid.hpp"

using namespace std::chrono_literals;

namespace
{
constexpr double kPi = 3.14159265358979323846;

double wrap_pi(double angle)
{
  return std::remainder(angle, 2.0 * kPi);
}

struct Quaternion
{
  double x;
  double y;
  double z;
  double w;
};

std::array<double, 3> rpy_from_quaternion(const Quaternion & q)
{
  const double sin_roll = 2.0 * (q.w * q.x + q.y * q.z);
  const double cos_roll = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  const double roll = std::atan2(sin_roll, cos_roll);

  const double sin_pitch = 2.0 * (q.w * q.y - q.z * q.x);
  const double pitch = std::asin(std::clamp(sin_pitch, -1.0, 1.0));

  const double sin_yaw = 2.0 * (q.w * q.z + q.x * q.y);
  const double cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double yaw = std::atan2(sin_yaw, cos_yaw);
  return {roll, pitch, yaw};
}

std::array<double, 3> rotate_vector(const Quaternion & q, const std::array<double, 3> & v)
{
  const std::array<double, 3> qv{q.x, q.y, q.z};
  const std::array<double, 3> cross1{
    qv[1] * v[2] - qv[2] * v[1],
    qv[2] * v[0] - qv[0] * v[2],
    qv[0] * v[1] - qv[1] * v[0]};
  const std::array<double, 3> cross2{
    qv[1] * cross1[2] - qv[2] * cross1[1],
    qv[2] * cross1[0] - qv[0] * cross1[2],
    qv[0] * cross1[1] - qv[1] * cross1[0]};
  return {
    v[0] + 2.0 * (q.w * cross1[0] + cross2[0]),
    v[1] + 2.0 * (q.w * cross1[1] + cross2[1]),
    v[2] + 2.0 * (q.w * cross1[2] + cross2[2])};
}
}  // namespace

class DepthAttitudeController final : public rclcpp::Node
{
public:
  DepthAttitudeController()
  : Node("depth_attitude_controller"),
    depth_pid_(make_pid("depth")), roll_pid_(make_pid("roll")),
    pitch_pid_(make_pid("pitch")), yaw_pid_(make_pid("yaw")),
    surge_vel_pid_(make_pid("surge_vel")), sway_vel_pid_(make_pid("sway_vel")),
    yaw_rate_pid_(make_pid("yaw_rate"))
  {
    control_period_ = 1.0 / declare_parameter("control_rate", 50.0);
    d_filter_tau_ = declare_parameter("d_filter_tau", 0.03);
    depth_source_ = declare_parameter("depth_source", "sensor");
    surface_z_ = declare_parameter("depth_surface_z", 1.2);
    water_density_ = declare_parameter("depth_water_density", 1000.0);
    gravity_ = declare_parameter("depth_gravity", 9.81);
    atmospheric_pressure_ = declare_parameter("depth_atmospheric_pressure", 101325.0);
    net_buoyancy_ = declare_parameter("net_buoyancy", 0.0);
    odom_timeout_ = declare_parameter("odom_timeout", 0.5);
    desired_z_ = declare_parameter("desired_z", 0.0);
    desired_roll_ = declare_parameter("desired_roll", 0.0);
    desired_pitch_ = declare_parameter("desired_pitch", 0.0);
    desired_yaw_ = declare_parameter("desired_yaw", 0.0);
    surge_gain_ = declare_parameter("surge_gain", 50.0);
    sway_gain_ = declare_parameter("sway_gain", 50.0);
    vel_mode_ = declare_parameter("vel_mode", std::string("force"));
    yaw_mode_ = declare_parameter("yaw_mode", std::string("angle"));
    v_max_ = declare_parameter("v_max", 0.6);
    wz_max_ = declare_parameter("wz_max", 0.5);
    k_q_surge_ = declare_parameter("k_q_surge", 15.3);
    k_q_sway_ = declare_parameter("k_q_sway", 61.0);
    k_q_yaw_ = declare_parameter("k_q_yaw", 5.0);
    k_f_ = declare_parameter("k_f", 0.0);
    parameter_callback_handle_ = add_on_set_parameters_callback(
      std::bind(&DepthAttitudeController::on_parameters, this, std::placeholders::_1));

    wrench_pub_ = create_publisher<geometry_msgs::msg::Wrench>("/cmd_wrench", 10);
    state_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/controller_state", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, std::bind(&DepthAttitudeController::on_odom, this, std::placeholders::_1));
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&DepthAttitudeController::on_cmd_vel, this, std::placeholders::_1));
    applied_sub_ = create_subscription<geometry_msgs::msg::Wrench>(
      "/cmd_wrench_applied", 10,
      std::bind(&DepthAttitudeController::on_applied, this, std::placeholders::_1));
    saturation_sub_ = create_subscription<std_msgs::msg::Float64>(
      "/thrust_saturation", 10,
      std::bind(&DepthAttitudeController::on_saturation, this, std::placeholders::_1));
    depth_sub_ = create_subscription<sensor_msgs::msg::FluidPressure>(
      "/depth_sensor", 10,
      std::bind(&DepthAttitudeController::on_depth, this, std::placeholders::_1));
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(control_period_),
      std::bind(&DepthAttitudeController::on_timer, this));

    RCLCPP_INFO(get_logger(), "PID framework ready; publishing /cmd_wrench");
  }

private:
  rcl_interfaces::msg::SetParametersResult on_parameters(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & parameter : parameters) {
      if (parameter.get_name() == "desired_z") {
        desired_z_ = parameter.as_double();
      } else if (parameter.get_name() == "desired_roll") {
        desired_roll_ = parameter.as_double();
      } else if (parameter.get_name() == "desired_pitch") {
        desired_pitch_ = parameter.as_double();
      } else if (parameter.get_name() == "desired_yaw") {
        desired_yaw_ = parameter.as_double();
      } else if (parameter.get_name() == "vel_mode") {
        const auto next = parameter.as_string();
        if (next != vel_mode_) {
          surge_vel_pid_.reset();
          sway_vel_pid_.reset();
          vel_mode_ = next;
        }
      } else if (parameter.get_name() == "yaw_mode") {
        const auto next = parameter.as_string();
        if (next != yaw_mode_) {
          yaw_pid_.reset();
          yaw_rate_pid_.reset();
          yaw_mode_ = next;
        }
      } else if (parameter.get_name() == "v_max") {
        v_max_ = parameter.as_double();
      } else if (parameter.get_name() == "wz_max") {
        wz_max_ = parameter.as_double();
      } else if (parameter.get_name() == "k_q_surge") {
        k_q_surge_ = parameter.as_double();
      } else if (parameter.get_name() == "k_q_sway") {
        k_q_sway_ = parameter.as_double();
      } else if (parameter.get_name() == "k_q_yaw") {
        k_q_yaw_ = parameter.as_double();
      } else if (parameter.get_name() == "k_f") {
        k_f_ = parameter.as_double();
      }
    }
    return result;
  }

  auv_control::Pid make_pid(const std::string & axis)
  {
    const double kp = declare_parameter(axis + ".kp", 0.0);
    const double ki = declare_parameter(axis + ".ki", 0.0);
    const double kd = declare_parameter(axis + ".kd", 0.0);
    const double output_min = declare_parameter(axis + ".out_min", -1.0e9);
    const double output_max = declare_parameter(axis + ".out_max", 1.0e9);
    return auv_control::Pid(kp, ki, kd, output_min, output_max);
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const auto & pose = msg->pose.pose;
    const auto & twist = msg->twist.twist;
    const Quaternion orientation{pose.orientation.x, pose.orientation.y,
      pose.orientation.z, pose.orientation.w};
    rpy_ = rpy_from_quaternion(orientation);
    z_ = pose.position.z;
    odom_z_ = pose.position.z;
    z_rate_ = twist.linear.z;
    const Quaternion inverse_orientation{
      -orientation.x, -orientation.y, -orientation.z, orientation.w};
    raw_body_linear_velocity_ = {twist.linear.x, twist.linear.y, twist.linear.z};
    raw_body_angular_rate_ = rotate_vector(inverse_orientation,
      {twist.angular.x, twist.angular.y, twist.angular.z});
    const rclcpp::Time odom_time(msg->header.stamp);
    if (have_odom_stamp_) {
      odom_dt_ = (odom_time - last_odom_time_).seconds();
    }
    last_odom_time_ = odom_time;
    have_odom_stamp_ = odom_time.nanoseconds() > 0;
    have_odom_ = true;
  }

  void on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    surge_command_ = msg->linear.x;
    sway_command_ = msg->linear.y;
    yaw_rate_command_ = msg->angular.z;
  }

  void on_applied(const geometry_msgs::msg::Wrench::SharedPtr msg)
  {
    applied_wrench_ = *msg;
  }

  void on_saturation(const std_msgs::msg::Float64::SharedPtr msg)
  {
    saturation_scale_ = msg->data;
  }

  void on_depth(const sensor_msgs::msg::FluidPressure::SharedPtr msg)
  {
    const double depth_below_surface =
      (msg->fluid_pressure - atmospheric_pressure_) / (water_density_ * gravity_);
    sensor_z_ = surface_z_ - depth_below_surface;
    // Staleness is judged on local receive time, not msg->header.stamp: the
    // stamp is simulation time while now() follows this node's clock, and
    // comparing the two mixes timebases.
    last_depth_receive_time_ = now();
    have_depth_sensor_ = true;
  }

  void on_timer()
  {
    geometry_msgs::msg::Wrench wrench;
    const bool depth_unavailable = depth_source_ == "sensor" &&
      (!have_depth_sensor_ ||
      (now() - last_depth_receive_time_).seconds() > odom_timeout_);
    if (!have_odom_ || (now() - last_odom_time_).seconds() > odom_timeout_ ||
      depth_unavailable)
    {
      depth_pid_.reset();
      roll_pid_.reset();
      pitch_pid_.reset();
      yaw_pid_.reset();
      surge_vel_pid_.reset();
      sway_vel_pid_.reset();
      yaw_rate_pid_.reset();
      wrench_pub_->publish(wrench);
      return;
    }

    const double min_dt = 0.5 * control_period_;
    const double max_dt = 3.0 * control_period_;
    const double dt = std::clamp(odom_dt_, min_dt, max_dt);
    z_ = depth_source_ == "sensor" ? sensor_z_ : odom_z_;
    const double alpha = dt / (d_filter_tau_ + dt);
    if (!filter_initialized_) {
      filtered_body_angular_rate_ = raw_body_angular_rate_;
      filter_initialized_ = true;
    } else {
      for (std::size_t i = 0; i < filtered_body_angular_rate_.size(); ++i) {
        filtered_body_angular_rate_[i] = alpha * raw_body_angular_rate_[i] +
          (1.0 - alpha) * filtered_body_angular_rate_[i];
      }
    }
    RCLCPP_DEBUG(get_logger(), "actual_dt=%.6f s (raw odom dt=%.6f s)", dt, odom_dt_);
    const double vx_cmd = std::clamp(surge_command_, -v_max_, v_max_);
    const double vy_cmd = std::clamp(sway_command_, -v_max_, v_max_);
    const double wz_cmd = std::clamp(yaw_rate_command_, -wz_max_, wz_max_);
    const bool command_clamped = vx_cmd != surge_command_ ||
      vy_cmd != sway_command_ || wz_cmd != yaw_rate_command_;
    if (vel_mode_ == "velocity") {
      wrench.force.x = k_f_ * vx_cmd + k_q_surge_ * vx_cmd * std::abs(vx_cmd) +
        surge_vel_pid_.update(vx_cmd - raw_body_linear_velocity_[0], 0.0, dt);
      wrench.force.y = k_q_sway_ * vy_cmd * std::abs(vy_cmd) +
        sway_vel_pid_.update(vy_cmd - raw_body_linear_velocity_[1], 0.0, dt);
    } else {
      wrench.force.x = surge_gain_ * surge_command_;
      wrench.force.y = sway_gain_ * sway_command_;
    }
    wrench.force.z = -net_buoyancy_ + depth_pid_.update(desired_z_ - z_, z_rate_, dt);
    wrench.torque.x = roll_pid_.update(
      wrap_pi(desired_roll_ - rpy_[0]), filtered_body_angular_rate_[0], dt);
    wrench.torque.y = pitch_pid_.update(
      wrap_pi(desired_pitch_ - rpy_[1]), filtered_body_angular_rate_[1], dt);
    if (yaw_mode_ == "rate") {
      wrench.torque.z = k_q_yaw_ * wz_cmd * std::abs(wz_cmd) +
        yaw_rate_pid_.update(wz_cmd - filtered_body_angular_rate_[2], 0.0, dt);
    } else {
      wrench.torque.z = yaw_pid_.update(
        wrap_pi(desired_yaw_ - rpy_[2]), filtered_body_angular_rate_[2], dt);
    }
    wrench_pub_->publish(wrench);

    std_msgs::msg::Float64MultiArray state;
    state.data = {
      desired_yaw_, rpy_[2], wrap_pi(desired_yaw_ - rpy_[2]),
      raw_body_angular_rate_[2], filtered_body_angular_rate_[2], wrench.torque.z,
      applied_wrench_.torque.z, wrench.force.z, applied_wrench_.force.z,
      saturation_scale_, static_cast<double>(mode_), z_,
      static_cast<double>(cloud_admit_), dt,
      vx_cmd, raw_body_linear_velocity_[0], vy_cmd, raw_body_linear_velocity_[1],
      wz_cmd, filtered_body_angular_rate_[2], static_cast<double>(command_clamped),
      rpy_[0], rpy_[1], wrench.torque.x, wrench.torque.y,
      applied_wrench_.torque.x, applied_wrench_.torque.y,
      filtered_body_angular_rate_[0], filtered_body_angular_rate_[1]};
    state_pub_->publish(state);
  }

  double control_period_{0.02};
  double d_filter_tau_{0.03};
  std::string depth_source_{"sensor"};
  double surface_z_{1.2};
  double water_density_{1000.0};
  double gravity_{9.81};
  double atmospheric_pressure_{101325.0};
  double net_buoyancy_{0.0};
  double odom_timeout_{0.5};
  double desired_z_{0.0};
  double desired_roll_{0.0};
  double desired_pitch_{0.0};
  double desired_yaw_{0.0};
  double surge_gain_{50.0};
  double sway_gain_{50.0};
  std::string vel_mode_{"force"};
  std::string yaw_mode_{"angle"};
  double v_max_{0.6};
  double wz_max_{0.5};
  double k_q_surge_{15.3};
  double k_q_sway_{61.0};
  double k_q_yaw_{5.0};
  double k_f_{0.0};
  double z_{0.0};
  double odom_z_{0.0};
  double sensor_z_{0.0};
  double z_rate_{0.0};
  double surge_command_{0.0};
  double sway_command_{0.0};
  double yaw_rate_command_{0.0};
  std::array<double, 3> rpy_{};
  std::array<double, 3> raw_body_angular_rate_{};
  std::array<double, 3> raw_body_linear_velocity_{};
  std::array<double, 3> filtered_body_angular_rate_{};
  bool filter_initialized_{false};
  bool have_depth_sensor_{false};
  bool have_odom_{false};
  bool have_odom_stamp_{false};
  rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_depth_receive_time_{0, 0, RCL_ROS_TIME};
  double odom_dt_{0.02};
  double saturation_scale_{1.0};
  int mode_{0};
  int cloud_admit_{0};
  geometry_msgs::msg::Wrench applied_wrench_;
  auv_control::Pid depth_pid_;
  auv_control::Pid roll_pid_;
  auv_control::Pid pitch_pid_;
  auv_control::Pid yaw_pid_;
  auv_control::Pid surge_vel_pid_;
  auv_control::Pid sway_vel_pid_;
  auv_control::Pid yaw_rate_pid_;
  rclcpp::Publisher<geometry_msgs::msg::Wrench>::SharedPtr wrench_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr state_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr applied_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr saturation_sub_;
  rclcpp::Subscription<sensor_msgs::msg::FluidPressure>::SharedPtr depth_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DepthAttitudeController>());
  rclcpp::shutdown();
  return 0;
}
