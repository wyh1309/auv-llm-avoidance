#include "auv_control/lidar_returns.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <yaml-cpp/yaml.h>

#include "auv_control/avoidance_policy.hpp"
#include "auv_control/risk_gate.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kFrontHalfAngle = 25.0 * kPi / 180.0;

template<typename T>
T required_value(const YAML::Node & root, const std::string & key)
{
  const auto value = root[key];
  if (!value || value.IsNull()) {
    throw std::runtime_error("avoidance.yaml is missing required key: " + key);
  }
  try {
    return value.as<T>();
  } catch (const YAML::Exception & error) {
    throw std::runtime_error(
            "invalid avoidance.yaml value for " + key + ": " + error.what());
  }
}

std::string avoidance_config_path()
{
  return ament_index_cpp::get_package_share_directory("auv_control") +
         "/config/avoidance.yaml";
}
}  // namespace

class AuvLocalAvoider final : public rclcpp::Node
{
public:
  AuvLocalAvoider()
  : Node("auv_local_avoider")
  {
    const auto config_path = avoidance_config_path();
    const auto yaml = YAML::LoadFile(config_path);
    if (!yaml.IsMap()) {
      throw std::runtime_error("avoidance.yaml must contain a top-level mapping");
    }

    const auto cloud_policy = declare_from_yaml<std::string>(yaml, "cloud_policy");
    const auto v_max = declare_from_yaml<double>(yaml, "v_max");
    const auto wz_max = declare_from_yaml<double>(yaml, "wz_max");
    const auto v_slow = declare_from_yaml<double>(yaml, "v_slow");
    const auto d_safe = declare_from_yaml<double>(yaml, "d_safe");
    const auto scan_frame = declare_from_yaml<std::string>(yaml, "scan_frame");
    const auto approach_term = declare_from_yaml<bool>(yaml, "approach_term");
    const auto k_r = declare_from_yaml<double>(yaml, "k_r");
    const auto d0 = declare_from_yaml<double>(yaml, "d0");
    const auto k_psi = declare_from_yaml<double>(yaml, "k_psi");
    const auto wz_min_turn = declare_from_yaml<double>(yaml, "wz_min_turn");
    const auto v_y_max = declare_from_yaml<double>(yaml, "v_y_max");
    const auto side_hysteresis = declare_from_yaml<double>(yaml, "side_hysteresis");
    const auto w_d = declare_from_yaml<double>(yaml, "w_d");
    const auto w_v = declare_from_yaml<double>(yaml, "w_v");
    const auto w_e = declare_from_yaml<double>(yaml, "w_e");
    const auto v_ref = declare_from_yaml<double>(yaml, "v_ref");
    const auto e_ref = declare_from_yaml<double>(yaml, "e_ref");
    const auto r_cloud = declare_from_yaml<double>(yaml, "R_cloud");
    const auto r_lo = declare_from_yaml<double>(yaml, "R_lo");
    const auto r_hi = declare_from_yaml<double>(yaml, "R_hi");
    const auto tau_dwell = declare_from_yaml<double>(yaml, "tau_dwell");
    const auto kappa = declare_from_yaml<double>(yaml, "kappa");
    const auto sigma0 = declare_from_yaml<double>(yaml, "sigma0");
    const auto gamma = declare_from_yaml<double>(yaml, "gamma");
    const auto poll_period_p1 = declare_from_yaml<double>(yaml, "poll_period_p1");
    const auto poll_period_p2 = declare_from_yaml<double>(yaml, "poll_period_p2");
    const auto cloud_timeout_s = declare_from_yaml<double>(yaml, "cloud_timeout_s");
    const auto latest_reply_only = declare_from_yaml<bool>(yaml, "latest_reply_only");
    const auto max_inflight = declare_from_yaml<int>(yaml, "max_inflight");
    const auto noise_gate_pct = declare_from_yaml<int>(yaml, "noise_gate_pct");

    scan_frame_ = scan_frame;
    d_safe_ = d_safe;
    w_d_ = w_d;
    w_v_ = w_v;
    w_e_ = w_e;
    v_ref_ = v_ref;
    e_ref_ = e_ref;
    // Eq.(12) look-ahead horizon: the cloud round-trip budget, used as a
    // constant. Measured latency is deliberately not used here because its
    // jitter would be amplified into geometric jitter with no dwell to damp it.
    tau_ = cloud_timeout_s;
    kappa_ = kappa;
    sigma0_ = sigma0;
    gamma_ = gamma;
    gate_params_ = auv_control::risk_gate::Parameters{
      d_safe, w_d, w_v, w_e, v_ref, e_ref, cloud_timeout_s, kappa, sigma0, gamma};

    if (cloud_policy != "P0" && cloud_policy != "P1" &&
      cloud_policy != "P2" && cloud_policy != "P3")
    {
      throw std::runtime_error("cloud_policy must be one of P0, P1, P2, P3");
    }

    RCLCPP_INFO(get_logger(), "Loaded avoidance configuration from %s", config_path.c_str());
    RCLCPP_INFO(get_logger(), "cloud_policy=%s", cloud_policy.c_str());
    RCLCPP_INFO(get_logger(), "v_max=%.6g", v_max);
    RCLCPP_INFO(get_logger(), "wz_max=%.6g", wz_max);
    RCLCPP_INFO(get_logger(), "v_slow=%.6g", v_slow);
    RCLCPP_INFO(get_logger(), "d_safe=%.6g", d_safe);
    RCLCPP_INFO(get_logger(), "scan_frame=%s", scan_frame.c_str());
    RCLCPP_INFO(get_logger(), "approach_term=%s", approach_term ? "true" : "false");
    RCLCPP_INFO(get_logger(), "k_r=%.6g", k_r);
    RCLCPP_INFO(get_logger(), "d0=%.6g", d0);
    RCLCPP_INFO(get_logger(), "k_psi=%.6g", k_psi);
    RCLCPP_INFO(get_logger(), "wz_min_turn=%.6g", wz_min_turn);
    RCLCPP_INFO(get_logger(), "v_y_max=%.6g", v_y_max);
    RCLCPP_INFO(get_logger(), "side_hysteresis=%.6g", side_hysteresis);
    RCLCPP_INFO(get_logger(), "w_d=%.6g", w_d);
    RCLCPP_INFO(get_logger(), "w_v=%.6g", w_v);
    RCLCPP_INFO(get_logger(), "w_e=%.6g", w_e);
    RCLCPP_INFO(get_logger(), "v_ref=%.6g", v_ref);
    RCLCPP_INFO(get_logger(), "e_ref=%.6g", e_ref);
    RCLCPP_INFO(get_logger(), "R_cloud=%.6g", r_cloud);
    RCLCPP_INFO(get_logger(), "R_lo=%.6g", r_lo);
    RCLCPP_INFO(get_logger(), "R_hi=%.6g", r_hi);
    RCLCPP_INFO(get_logger(), "tau_dwell=%.6g", tau_dwell);
    RCLCPP_INFO(get_logger(), "kappa=%.6g", kappa);
    RCLCPP_INFO(get_logger(), "sigma0=%.6g", sigma0);
    RCLCPP_INFO(get_logger(), "gamma=%.6g", gamma);
    RCLCPP_INFO(get_logger(), "poll_period_p1=%.6g", poll_period_p1);
    RCLCPP_INFO(get_logger(), "poll_period_p2=%.6g", poll_period_p2);
    RCLCPP_INFO(get_logger(), "cloud_timeout_s=%.6g", cloud_timeout_s);
    RCLCPP_INFO(get_logger(), "latest_reply_only=%s", latest_reply_only ? "true" : "false");
    RCLCPP_INFO(get_logger(), "max_inflight=%d", max_inflight);
    RCLCPP_INFO(get_logger(), "noise_gate_pct=%d", noise_gate_pct);
    RCLCPP_INFO(
      get_logger(),
      "gate/cloud parameters loaded for consistency; consumed by later T15/T19R work");

    const auto sim_time_result = set_parameter(rclcpp::Parameter("use_sim_time", true));
    if (!sim_time_result.successful) {
      throw std::runtime_error("failed to enable use_sim_time: " + sim_time_result.reason);
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, false);

    policy_ = std::make_unique<ApfPolicy>(
      k_r, d0, k_psi, wz_min_turn, v_y_max, wz_max, side_hysteresis,
      v_max, v_slow, v_ref, r_hi);
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    state_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/avoidance_state", 10);
    cloud_admit_pub_ = create_publisher<std_msgs::msg::Bool>("/cloud_admit", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      std::bind(&AuvLocalAvoider::on_odom, this, std::placeholders::_1));
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", 10,
      std::bind(&AuvLocalAvoider::on_scan, this, std::placeholders::_1));
    goal_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/goal_cmd_vel", 10,
      std::bind(&AuvLocalAvoider::on_goal, this, std::placeholders::_1));
    heading_error_sub_ = create_subscription<std_msgs::msg::Float64>(
      "/goal_heading_error", 10,
      std::bind(&AuvLocalAvoider::on_heading_error, this, std::placeholders::_1));

    last_tick_ = now();
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(0.1),
      std::bind(&AuvLocalAvoider::on_timer, this));
    RCLCPP_INFO(get_logger(), "L1 forward-relevant avoidance ready at 10 Hz using simulation time");
  }

private:
  template<typename T>
  T declare_from_yaml(const YAML::Node & yaml, const std::string & key)
  {
    return declare_parameter<T>(key, required_value<T>(yaml, key));
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    pose_.x = msg->pose.pose.position.x;
    pose_.y = msg->pose.pose.position.y;
    const auto & q = msg->pose.pose.orientation;
    pose_.yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    if (!scan_geometry_checked_) {
      if (msg->ranges.size() != 360 ||
        std::abs(static_cast<double>(msg->angle_increment) - kPi / 180.0) >= 1e-6 ||
        std::abs(static_cast<double>(msg->angle_min) + kPi) >= 1e-6)
      {
        throw std::runtime_error(
                "LaserScan geometry must be 360 samples, 1 degree increment, angle_min=-pi");
      }
      if (!auv_control::risk_gate::range_is_identifiable(msg->range_max, gate_params_)) {
        const auto required = auv_control::risk_gate::range_identifiability_bound(gate_params_);
        throw std::runtime_error(
                "LaserScan range_max is too small for open-water gate identification: " +
                std::to_string(msg->range_max) + " m, required > " +
                std::to_string(required) + " m from (1+w_v+w_e)*d_safe+v_ref*tau " +
                "with w_v=" + std::to_string(gate_params_.w_v) +
                ", w_e=" + std::to_string(gate_params_.w_e) +
                ", d_safe=" + std::to_string(gate_params_.d_safe) +
                ", v_ref=" + std::to_string(gate_params_.v_ref) +
                ", tau=" + std::to_string(gate_params_.tau));
      }
      scan_geometry_checked_ = true;
    }
    if (msg->header.frame_id != scan_frame_) {
      throw std::runtime_error(
              "LaserScan frame_id '" + msg->header.frame_id +
              "' does not match configured scan_frame '" + scan_frame_ + "'");
    }

    std::vector<double> next_scan(msg->ranges.size(), std::numeric_limits<double>::infinity());
    scan_range_max_ = msg->range_max;
    double next_d_min = scan_range_max_;
    double next_d_front = scan_range_max_;
    double next_d_left = scan_range_max_;
    double next_d_right = scan_range_max_;
    bool next_has_valid_returns = false;
    for (std::size_t i = 0; i < next_scan.size(); ++i) {
      const auto raw = msg->ranges[i];
      const bool valid = std::isfinite(raw) &&
        raw >= msg->range_min && raw <= msg->range_max;
      if (!valid) {
        continue;
      }

      const double range = static_cast<double>(raw);
      next_scan[i] = range;
      next_has_valid_returns = true;
      if (range < next_d_min) {
        next_d_min = range;
      }
      const double angle = static_cast<double>(msg->angle_min) +
        static_cast<double>(i) * msg->angle_increment;
      if (std::abs(angle) <= kFrontHalfAngle) {
        next_d_front = std::min(next_d_front, range);
      }
      if (i >= 190 && i <= 260) {
        next_d_left = std::min(next_d_left, range);
      } else if (i >= 100 && i <= 170) {
        next_d_right = std::min(next_d_right, range);
      }
    }

    if (!next_has_valid_returns) {
      scan_ = std::move(next_scan);
      d_min_ = next_d_min;
      d_front_ = next_d_front;
      d_left_ = next_d_left;
      d_right_ = next_d_right;
      has_valid_returns_ = false;
      beta_ = 0.0;
      forward_return_ = {};
      closest_x_body_ = 0.0;
      closest_y_body_ = 0.0;
      v_r_ = 0.0;
      have_previous_valid_scan_ = false;
      return;
    }

    const rclcpp::Time scan_time(msg->header.stamp, RCL_ROS_TIME);
    geometry_msgs::msg::TransformStamped base_from_scan;
    try {
      base_from_scan = static_cast<const tf2::BufferCore &>(*tf_buffer_).lookupTransform(
        "base_link", scan_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Waiting for scan transform: %s", error.what());
      scan_ = std::move(next_scan);
      scan_range_max_ = msg->range_max;
      d_min_ = scan_range_max_;
      d_front_ = scan_range_max_;
      d_left_ = scan_range_max_;
      d_right_ = scan_range_max_;
      has_valid_returns_ = false;
      beta_ = 0.0;
      forward_return_ = {};
      closest_x_body_ = 0.0;
      closest_y_body_ = 0.0;
      v_r_ = 0.0;
      have_previous_valid_scan_ = false;
      return;
    }

    auv_control::LidarReturns returns;
    const auto & q = base_from_scan.transform.rotation;
    for (std::size_t i = 0; i < next_scan.size(); ++i) {
      const double range = next_scan[i];
      if (!std::isfinite(range)) {
        continue;
      }
      const double angle = static_cast<double>(msg->angle_min) +
        static_cast<double>(i) * msg->angle_increment;
      const double point_x = range * std::cos(angle);
      const double point_y = range * std::sin(angle);
      const double x = base_from_scan.transform.translation.x +
        (1.0 - 2.0 * (q.y * q.y + q.z * q.z)) * point_x +
        2.0 * (q.x * q.y - q.z * q.w) * point_y;
      const double y = base_from_scan.transform.translation.y +
        2.0 * (q.x * q.y + q.z * q.w) * point_x +
        (1.0 - 2.0 * (q.x * q.x + q.z * q.z)) * point_y;
      returns.observe(range, msg->range_min, msg->range_max, x, y);
    }
    // Global diagnostics and the L1 candidate are selected independently.
    const double next_beta = returns.closest.beta;
    closest_x_body_ = returns.closest.x;
    closest_y_body_ = returns.closest.y;
    forward_return_ = returns.forward;

    if (!have_previous_valid_scan_) {
      v_r_ = 0.0;
    } else {
      const double scan_dt = (scan_time - previous_scan_time_).seconds();
      v_r_ = scan_dt > 0.0 ? -(next_d_min - previous_d_min_) / scan_dt : 0.0;
    }

    scan_ = std::move(next_scan);
    d_min_ = next_d_min;
    d_front_ = next_d_front;
    d_left_ = next_d_left;
    d_right_ = next_d_right;
    has_valid_returns_ = true;
    beta_ = next_beta;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "scan nearest: d_min=%.3f m beta=%.2f deg left=%.3f right=%.3f",
      d_min_, beta_ * 180.0 / kPi, d_left_, d_right_);
    previous_scan_time_ = scan_time;
    previous_d_min_ = d_min_;
    have_previous_valid_scan_ = true;
  }

  void on_goal(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    latest_goal_ = *msg;
    have_goal_ = true;
    if (!have_t_run_start_ && msg->linear.x > 0.0) {
      t_run_start_ = now();
      have_t_run_start_ = true;
    }
  }

  void on_heading_error(const std_msgs::msg::Float64::SharedPtr msg)
  {
    latest_heading_error_ = msg->data;
    have_heading_error_ = true;
  }

  void on_timer()
  {
    const auto tick = now();
    last_tick_ = tick;

    const double goal_speed = have_goal_ ?
      std::hypot(latest_goal_.linear.x, latest_goal_.linear.y) : 0.0;
    const double heading_error = !have_heading_error_ || goal_speed < 0.05 ? 0.0 :
      std::abs(latest_heading_error_);
    const double t_run = have_t_run_start_ ?
      std::max(0.0, (tick - t_run_start_).seconds()) : 0.0;
    const double r_prev = have_previous_R_ ? previous_R_ : 0.0;
    // For R <= 0, sigma equals sigma_b.
    const double sigma_b = auv_control::risk_gate::sigma_base(t_run, gate_params_);
    const double sigma = auv_control::risk_gate::sigma(t_run, r_prev, gate_params_);
    // Eq.(12) distance term: predicted clearance, NO positive part. R must be
    // able to go negative; open water legitimately reaches the -6 range and the
    // admission test R < R_cloud = 0 depends on that sign.
    const double d_pred = auv_control::risk_gate::predicted_clearance(d_min_, v_r_, tau_);
    // No valid return: d_min_ is already range_max and v_r_ is 0, so the same
    // formula gives the open-water value (about -6.7), which admission needs.
    const double risk = auv_control::risk_gate::risk(
      d_min_, v_r_, heading_error, sigma, gate_params_);
    // The speed tier keeps scoring on the INSTANTANEOUS clearance. Using
    // d_pred here would put sparse (d_min = 1.13 -> d_pred = 0.53 -> R ~ 0.59)
    // into the slow tier the moment it powers up and change T for all arms.
    const double tier_proximity = std::min(1.0, 1.0 - d_min_ / d_safe_);
    const double tier_risk = has_valid_returns_ ?
      gate_params_.w_d * tier_proximity +
      gate_params_.w_v * auv_control::risk_gate::closing_term(v_r_, gate_params_) +
      gate_params_.w_e * auv_control::risk_gate::heading_term(
      heading_error, sigma, gate_params_) : 0.0;
    previous_R_ = risk;
    current_R_ = risk;
    current_tier_R_ = tier_risk;
    have_previous_R_ = true;

    bool policy_active = false;
    int policy_side = 1;
    if (have_goal_) {
      const auto policy_output = policy_->compute(
        latest_goal_.linear.x, latest_goal_.linear.y, latest_goal_.angular.z,
        forward_return_.valid, forward_return_.range, d_front_, d_left_, d_right_,
        forward_return_.beta, v_r_, current_R_);
      policy_active = policy_output.active;
      policy_side = policy_output.side;
      geometry_msgs::msg::Twist output = latest_goal_;
      if (policy_output.active) {
        // Near a valid obstacle, L1 owns all three body-frame command channels.
        output.linear.x = std::min(latest_goal_.linear.x, policy_output.command[0]);
        output.linear.y = policy_output.command[1];
        output.angular.z = policy_output.command[2];
      } else {
        // No valid close return: preserve the outer goal command exactly.
        output.linear.x = latest_goal_.linear.x;
        output.linear.y = latest_goal_.linear.y;
        output.angular.z = latest_goal_.angular.z;
      }
      cmd_pub_->publish(output);
    }

    std_msgs::msg::Bool cloud_admit;
    // TODO(T19R): replace the placeholder with the implemented cloud-admission state machine.
    cloud_admit.data = false;
    cloud_admit_pub_->publish(cloud_admit);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "gate: d_min=%.3f d_pred=%.3f v_r=%.3f tau=%.2f R=%.4f R_tier=%.4f sigma_b=%.4f sigma=%.4f",
      d_min_, d_pred, v_r_, tau_, current_R_, current_tier_R_, sigma_b, sigma);

    std_msgs::msg::Float64MultiArray state;
    // Preserve the existing six fields. Append L1 diagnostics for reproducible
    // acceptance: active, side, valid returns, beta (rad), v_r, left, right.
    state.data = {
      0.0, current_R_, d_min_, 0.0, 0.0, d_front_,
      policy_active ? 1.0 : 0.0, static_cast<double>(policy_side),
      has_valid_returns_ ? 1.0 : 0.0, beta_, v_r_, d_left_, d_right_,
      closest_x_body_, closest_y_body_,
      has_valid_returns_ && closest_x_body_ > 0.0 ? 1.0 : 0.0,
      forward_return_.valid ? 1.0 : 0.0, forward_return_.range, forward_return_.beta,
      forward_return_.x, forward_return_.y};
    state_pub_->publish(state);
  }

  std::unique_ptr<ApfPolicy> policy_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr cloud_admit_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr heading_error_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  auv_control::LidarReturn forward_return_;
  double closest_x_body_{0.0};
  double closest_y_body_{0.0};
  Pose2D pose_{0.0, 0.0, 0.0};
  geometry_msgs::msg::Twist latest_goal_;
  std::vector<double> scan_;
  std::string scan_frame_;
  double d_safe_{1.3};
  double w_d_{1.0};
  double w_v_{0.0};
  double w_e_{0.0};
  double v_ref_{0.3};
  double e_ref_{0.2};
  double tau_{2.0};
  double kappa_{1.0};
  double sigma0_{0.05};
  double gamma_{0.2};
  auv_control::risk_gate::Parameters gate_params_{};
  rclcpp::Time t_run_start_{0, 0, RCL_ROS_TIME};
  bool have_t_run_start_{false};
  double latest_heading_error_{0.0};
  bool have_heading_error_{false};
  double beta_{0.0};
  double d_left_{10.0};
  double d_right_{10.0};
  double previous_R_{0.0};
  double current_R_{0.0};
  double current_tier_R_{0.0};
  bool have_previous_R_{false};
  bool scan_geometry_checked_{false};
  bool has_valid_returns_{false};
  double scan_range_max_{10.0};
  double d_min_{10.0};
  double d_front_{10.0};
  double v_r_{0.0};
  rclcpp::Time last_tick_{0, 0, RCL_ROS_TIME};
  rclcpp::Time previous_scan_time_{0, 0, RCL_ROS_TIME};
  double previous_d_min_{10.0};
  bool have_previous_valid_scan_{false};
  bool have_goal_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<AuvLocalAvoider>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("auv_local_avoider"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
