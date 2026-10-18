#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <ignition/math/Quaternion.hh>
#include <ignition/msgs/entity.pb.h>
#include <ignition/msgs/entity_wrench.pb.h>
#include <ignition/msgs/pose_v.pb.h>
#include <ignition/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

class ThrustToWrench final : public rclcpp::Node
{
  using Clock = std::chrono::steady_clock;

  struct Thruster
  {
    std::array<double, 3> position;
    std::array<double, 3> axis;
  };

public:
  ThrustToWrench()
  : Node("thrust_to_wrench")
  {
    const auto world = declare_parameter<std::string>("world_name", "auv_empty");
    model_name_ = declare_parameter<std::string>("model_name", "auv");
    const auto update_rate = declare_parameter<double>("update_rate", 50.0);
    const auto input_timeout = declare_parameter<double>("input_timeout", 0.5);

    if (update_rate <= 0.0 || input_timeout <= 0.0) {
      throw std::invalid_argument("update_rate and input_timeout must be positive");
    }
    input_timeout_ = std::chrono::duration<double>(input_timeout);

    const std::array<Thruster, 8> thrusters{{
      {{{0.18, 0.13, 0.01}}, {{0.7071067811865476, 0.7071067811865476, 0.0}}},
      {{{0.18, -0.13, 0.01}}, {{0.7071067811865476, -0.7071067811865476, 0.0}}},
      {{{0.08, 0.12, 0.0}}, {{0.0, 0.0, 1.0}}},
      {{{0.08, -0.12, 0.0}}, {{0.0, 0.0, 1.0}}},
      {{{-0.13, 0.12, 0.0}}, {{0.0, 0.0, 1.0}}},
      {{{-0.13, -0.12, 0.0}}, {{0.0, 0.0, 1.0}}},
      {{{-0.22, 0.13, 0.01}}, {{-0.7071067811865476, 0.7071067811865476, 0.0}}},
      {{{-0.22, -0.13, 0.01}}, {{-0.7071067811865476, -0.7071067811865476, 0.0}}}
    }};

    const std::string wrench_topic = "/world/" + world + "/wrench/persistent";
    const std::string clear_topic = "/world/" + world + "/wrench/clear";
    wrench_pub_ = gz_node_.Advertise<ignition::msgs::EntityWrench>(wrench_topic);
    clear_pub_ = gz_node_.Advertise<ignition::msgs::Entity>(clear_topic);
    if (!wrench_pub_ || !clear_pub_) {
      throw std::runtime_error("Failed to advertise ApplyLinkWrench topics");
    }

    const std::string pose_topic = "/world/" + world + "/pose/info";
    if (!gz_node_.Subscribe(pose_topic, &ThrustToWrench::on_pose, this)) {
      throw std::runtime_error("Failed to subscribe to " + pose_topic);
    }

    for (std::size_t i = 0; i < thrusters.size(); ++i) {
      const auto topic = "/thruster_" + std::to_string(i + 1) + "/thrust";
      subscriptions_.push_back(create_subscription<std_msgs::msg::Float64>(
        topic, 10,
        [this, i, geometry = thrusters[i]](std_msgs::msg::Float64::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          const auto & p = geometry.position;
          const auto & a = geometry.axis;
          const std::array<double, 3> force{{a[0] * msg->data, a[1] * msg->data, a[2] * msg->data}};
          body_force_[0] += force[0] - last_forces_[i][0];
          body_force_[1] += force[1] - last_forces_[i][1];
          body_force_[2] += force[2] - last_forces_[i][2];
          body_torque_[0] += p[1] * force[2] - p[2] * force[1] - last_torques_[i][0];
          body_torque_[1] += p[2] * force[0] - p[0] * force[2] - last_torques_[i][1];
          body_torque_[2] += p[0] * force[1] - p[1] * force[0] - last_torques_[i][2];
          last_forces_[i] = force;
          last_torques_[i] = {{
            p[1] * force[2] - p[2] * force[1],
            p[2] * force[0] - p[0] * force[2],
            p[0] * force[1] - p[1] * force[0]}};
          received_thrust_ = true;
          last_input_ = Clock::now();
        }));
    }

    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(1.0 / update_rate)),
      std::bind(&ThrustToWrench::publish_wrench, this));
    RCLCPP_INFO(get_logger(), "Publishing persistent Fortress wrench for model '%s' in world '%s'",
      model_name_.c_str(), world.c_str());
  }

private:
  void on_pose(const ignition::msgs::Pose_V & msg)
  {
    for (const auto & pose : msg.pose()) {
      if (pose.name() == model_name_) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto & q = pose.orientation();
        orientation_ = ignition::math::Quaterniond(q.w(), q.x(), q.y(), q.z());
        have_pose_ = true;
        return;
      }
    }
  }

  void publish_wrench()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!received_thrust_) {
      return;
    }
    if (Clock::now() - last_input_ > input_timeout_) {
      if (!wrench_cleared_) {
        ignition::msgs::Entity entity;
        entity.set_name(model_name_);
        entity.set_type(ignition::msgs::Entity::MODEL);
        clear_pub_.Publish(entity);
        wrench_cleared_ = true;
        // The next command must republish even if it matches the last one,
        // and any half-finished clear/wrench pair is abandoned.
        wrench_published_ = false;
        clear_pending_ = false;
      }
      return;
    }
    wrench_cleared_ = false;
    if (!have_pose_) {
      return;
    }

    const ignition::math::Vector3d body_f(
      body_force_[0], body_force_[1], body_force_[2]);
    const ignition::math::Vector3d body_t(
      body_torque_[0], body_torque_[1], body_torque_[2]);

    // ApplyLinkWrench ACCUMULATES successive persistent wrenches rather than
    // replacing them, so every new wrench must be preceded by a clear. But
    // clear and wrench travel on two separate Ignition topics with no
    // cross-topic ordering guarantee, and a clear landing after its own
    // wrench wipes it for that step. Measured: publishing both every timer
    // cycle delivered only ~1% of the commanded force (0.049 m/s against a
    // 0.570 m/s predicted terminal speed, while a single un-cleared wrench
    // reaches 0.570 m/s). Hence two rules:
    //   (a) gate on the BODY-frame command, which is rotation invariant --
    //       an earlier world-frame gate was defeated by pitch oscillation
    //       perturbing the rotated vector every cycle;
    //   (b) send clear and wrench in SEPARATE timer cycles so they cannot
    //       race, costing one cycle (20 ms) of zero force per change.
    if (clear_pending_) {
      send_wrench(body_f, body_t);
      clear_pending_ = false;
      return;
    }
    if (!needs_republish(body_f, body_t)) {
      return;
    }

    // Clear now; the wrench itself goes out on the next cycle.
    ignition::msgs::Entity clear_entity;
    clear_entity.set_name(model_name_);
    clear_entity.set_type(ignition::msgs::Entity::MODEL);
    clear_pub_.Publish(clear_entity);
    clear_pending_ = true;
  }

  // Republish when the body-frame command changes, or when the hull has
  // rotated far enough that the cached world-frame wrench has gone stale.
  bool needs_republish(
    const ignition::math::Vector3d & body_f,
    const ignition::math::Vector3d & body_t) const
  {
    if (!wrench_published_) {
      return true;
    }
    if ((body_f - last_body_force_).Length() >= kWrenchEpsilon ||
      (body_t - last_body_torque_).Length() >= kWrenchEpsilon)
    {
      return true;
    }
    // Angle between the current and last published orientation is
    // 2*acos(|w|) of their relative quaternion.
    const auto rel = last_orientation_.Inverse() * orientation_;
    return std::abs(rel.W()) < kOrientationCosHalf;
  }

  void send_wrench(
    const ignition::math::Vector3d & body_f,
    const ignition::math::Vector3d & body_t)
  {
    const auto world_force = orientation_.RotateVector(body_f);
    const auto world_torque = orientation_.RotateVector(body_t);

    ignition::msgs::EntityWrench msg;
    msg.mutable_entity()->set_name(model_name_);
    msg.mutable_entity()->set_type(ignition::msgs::Entity::MODEL);
    auto * force = msg.mutable_wrench()->mutable_force();
    auto * torque = msg.mutable_wrench()->mutable_torque();
    force->set_x(world_force.X());
    force->set_y(world_force.Y());
    force->set_z(world_force.Z());
    torque->set_x(world_torque.X());
    torque->set_y(world_torque.Y());
    torque->set_z(world_torque.Z());
    wrench_pub_.Publish(msg);

    last_body_force_ = body_f;
    last_body_torque_ = body_t;
    last_orientation_ = orientation_;
    wrench_published_ = true;
  }

  ignition::transport::Node gz_node_;
  ignition::transport::Node::Publisher wrench_pub_;
  ignition::transport::Node::Publisher clear_pub_;
  std::string model_name_;
  std::vector<rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex mutex_;
  std::array<std::array<double, 3>, 8> last_forces_{};
  std::array<std::array<double, 3>, 8> last_torques_{};
  std::array<double, 3> body_force_{};
  std::array<double, 3> body_torque_{};
  ignition::math::Quaterniond orientation_;
  Clock::time_point last_input_{};
  std::chrono::duration<double> input_timeout_{0.5};
  bool received_thrust_{false};
  bool have_pose_{false};
  bool wrench_cleared_{false};
  // Republish when the body-frame command moves by this much (N or N*m).
  static constexpr double kWrenchEpsilon{1e-3};
  // cos(5 deg / 2): republish once the hull has rotated ~5 deg, bounding how
  // stale the cached world-frame wrench may get.
  static constexpr double kOrientationCosHalf{0.99904822};
  ignition::math::Vector3d last_body_force_{};
  ignition::math::Vector3d last_body_torque_{};
  ignition::math::Quaterniond last_orientation_{};
  bool wrench_published_{false};
  // True between a clear and its wrench, which go out on separate cycles.
  bool clear_pending_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ThrustToWrench>());
  rclcpp::shutdown();
  return 0;
}
