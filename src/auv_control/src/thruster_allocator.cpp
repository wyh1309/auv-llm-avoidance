#include <array>
#include <algorithm>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/QR>
#include <geometry_msgs/msg/wrench.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

class ThrusterAllocator final : public rclcpp::Node
{
public:
  ThrusterAllocator()
  : Node("thruster_allocator")
  {
    max_thrust_ = {{30.7, 30.7, 16.7, 16.7, 16.7, 16.7, 30.7, 30.7}};
    min_thrust_ = {{-28.0, -28.0, -14.2, -14.2, -14.2, -14.2, -28.0, -28.0}};

    build_allocation_matrix();
    for (std::size_t i = 0; i < publishers_.size(); ++i) {
      const auto topic = "/thruster_" + std::to_string(i + 1) + "/thrust";
      publishers_[i] = create_publisher<std_msgs::msg::Float64>(topic, 10);
    }
    applied_publisher_ = create_publisher<geometry_msgs::msg::Wrench>(
      "/cmd_wrench_applied", 10);
    subscription_ = create_subscription<geometry_msgs::msg::Wrench>(
      "/cmd_wrench", 10,
      std::bind(&ThrusterAllocator::on_cmd_wrench, this, std::placeholders::_1));
    saturation_publisher_ = create_publisher<std_msgs::msg::Float64>("/thrust_saturation", 10);
    horizontal_saturation_publisher_ = create_publisher<std_msgs::msg::Float64>(
      "/thrust_saturation_horizontal", 10);
    vertical_saturation_publisher_ = create_publisher<std_msgs::msg::Float64>(
      "/thrust_saturation_vertical", 10);

    RCLCPP_INFO(get_logger(), "Thruster allocator ready; listening on /cmd_wrench");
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

  void on_cmd_wrench(const geometry_msgs::msg::Wrench::SharedPtr msg)
  {
    Eigen::Matrix<double, 6, 1> command;
    command << msg->force.x, msg->force.y, msg->force.z,
      msg->torque.x, msg->torque.y, msg->torque.z;

    // Minimum-norm least-squares allocation accommodates the redundant thruster layout.
    Eigen::Matrix<double, 8, 1> thrusts =
      allocation_.completeOrthogonalDecomposition().solve(command);
    constexpr std::array<Eigen::Index, 4> horizontal{{0, 1, 6, 7}};
    constexpr std::array<Eigen::Index, 4> vertical{{2, 3, 4, 5}};
    const double horizontal_scale = group_scale(thrusts, horizontal);
    const double vertical_scale = group_scale(thrusts, vertical);
    for (const auto index : horizontal) {
      thrusts[index] *= horizontal_scale;
    }
    for (const auto index : vertical) {
      thrusts[index] *= vertical_scale;
    }

    publish_scale(horizontal_saturation_publisher_, horizontal_scale);
    publish_scale(vertical_saturation_publisher_, vertical_scale);
    publish_scale(saturation_publisher_, std::min(horizontal_scale, vertical_scale));

    const Eigen::Matrix<double, 6, 1> applied = allocation_ * thrusts;
    geometry_msgs::msg::Wrench applied_message;
    applied_message.force.x = applied[0];
    applied_message.force.y = applied[1];
    applied_message.force.z = applied[2];
    applied_message.torque.x = applied[3];
    applied_message.torque.y = applied[4];
    applied_message.torque.z = applied[5];
    applied_publisher_->publish(applied_message);

    for (Eigen::Index i = 0; i < thrusts.size(); ++i) {
      auto message = std_msgs::msg::Float64();
      message.data = std::clamp(
        thrusts[i], min_thrust_[static_cast<std::size_t>(i)],
        max_thrust_[static_cast<std::size_t>(i)]);
      publishers_[static_cast<std::size_t>(i)]->publish(message);
    }
  }

  template<std::size_t N>
  double group_scale(
    const Eigen::Matrix<double, 8, 1> & thrusts,
    const std::array<Eigen::Index, N> & indices) const
  {
    double scale = 1.0;
    for (const auto index : indices) {
      const auto i = static_cast<std::size_t>(index);
      const double limit = thrusts[index] >= 0.0 ? max_thrust_[i] : -min_thrust_[i];
      if (std::abs(thrusts[index]) > 1e-9) {
        scale = std::min(scale, limit / std::abs(thrusts[index]));
      }
    }
    return std::clamp(scale, 0.0, 1.0);
  }

  void publish_scale(
    const rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr & publisher,
    double value)
  {
    std_msgs::msg::Float64 message;
    message.data = value;
    publisher->publish(message);
  }

  Eigen::Matrix<double, 6, 8> allocation_{Eigen::Matrix<double, 6, 8>::Zero()};
  std::array<double, 8> max_thrust_{};
  std::array<double, 8> min_thrust_{};
  std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, 8> publishers_;
  rclcpp::Publisher<geometry_msgs::msg::Wrench>::SharedPtr applied_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr saturation_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr horizontal_saturation_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr vertical_saturation_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ThrusterAllocator>());
  rclcpp::shutdown();
  return 0;
}
