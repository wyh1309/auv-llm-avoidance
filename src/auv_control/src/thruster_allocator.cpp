#include <array>
#include <algorithm>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/QR>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

class ThrusterAllocator final : public rclcpp::Node
{
public:
  ThrusterAllocator()
  : Node("thruster_allocator")
  {
    declare_parameter("gain_surge", 50.0);
    declare_parameter("gain_sway", 50.0);
    declare_parameter("gain_heave", 40.0);
    declare_parameter("gain_roll", 20.0);
    declare_parameter("gain_pitch", 20.0);
    declare_parameter("gain_yaw", 20.0);
    declare_parameter("max_thrust", 30.7);
    declare_parameter("min_thrust", -28.0);

    gains_ << get_parameter("gain_surge").as_double(),
      get_parameter("gain_sway").as_double(), get_parameter("gain_heave").as_double(),
      get_parameter("gain_roll").as_double(), get_parameter("gain_pitch").as_double(),
      get_parameter("gain_yaw").as_double();
    max_thrust_ = get_parameter("max_thrust").as_double();
    min_thrust_ = get_parameter("min_thrust").as_double();
    if (min_thrust_ >= max_thrust_) {
      throw std::invalid_argument("min_thrust must be less than max_thrust");
    }

    build_allocation_matrix();
    for (std::size_t i = 0; i < publishers_.size(); ++i) {
      const auto topic = "/thruster_" + std::to_string(i + 1) + "/thrust";
      publishers_[i] = create_publisher<std_msgs::msg::Float64>(topic, 10);
    }
    subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&ThrusterAllocator::on_cmd_vel, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Thruster allocator ready; listening on /cmd_vel");
  }

private:
  void build_allocation_matrix()
  {
    constexpr std::array<std::array<double, 3>, 8> positions{{
      {{0.18, 0.13, 0.01}}, {{0.18, -0.13, 0.01}},
      {{0.08, 0.12, 0.0}}, {{0.08, -0.12, 0.0}},
      {{-0.13, 0.12, 0.0}}, {{-0.13, -0.12, 0.0}},
      {{-0.22, 0.13, 0.01}}, {{-0.22, -0.13, 0.01}}
    }};
    constexpr double diagonal = 0.7071067811865476;
    constexpr std::array<std::array<double, 3>, 8> axes{{
      {{diagonal, diagonal, 0.0}}, {{diagonal, -diagonal, 0.0}},
      {{0.0, 0.0, 1.0}}, {{0.0, 0.0, 1.0}},
      {{0.0, 0.0, 1.0}}, {{0.0, 0.0, 1.0}},
      {{-diagonal, diagonal, 0.0}}, {{-diagonal, -diagonal, 0.0}}
    }};

    for (Eigen::Index i = 0; i < 8; ++i) {
      const Eigen::Vector3d position(positions[static_cast<std::size_t>(i)].data());
      const Eigen::Vector3d axis(axes[static_cast<std::size_t>(i)].data());
      const Eigen::Vector3d torque = position.cross(axis);
      allocation_.block<3, 1>(0, i) = axis;
      allocation_.block<3, 1>(3, i) = torque;
    }
  }

  void on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    Eigen::Matrix<double, 6, 1> command;
    command << msg->linear.x, msg->linear.y, msg->linear.z,
      msg->angular.x, msg->angular.y, msg->angular.z;
    const Eigen::Matrix<double, 6, 1> desired_wrench = gains_.asDiagonal() * command;

    // Minimum-norm least-squares allocation accommodates the redundant thruster layout.
    Eigen::Matrix<double, 8, 1> thrusts =
      allocation_.completeOrthogonalDecomposition().solve(desired_wrench);
    for (Eigen::Index i = 0; i < thrusts.size(); ++i) {
      auto message = std_msgs::msg::Float64();
      message.data = std::clamp(thrusts[i], min_thrust_, max_thrust_);
      publishers_[static_cast<std::size_t>(i)]->publish(message);
    }
  }

  Eigen::Matrix<double, 6, 8> allocation_{Eigen::Matrix<double, 6, 8>::Zero()};
  Eigen::Matrix<double, 6, 1> gains_{Eigen::Matrix<double, 6, 1>::Ones()};
  double max_thrust_{30.7};
  double min_thrust_{-28.0};
  std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, 8> publishers_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ThrusterAllocator>());
  rclcpp::shutdown();
  return 0;
}
