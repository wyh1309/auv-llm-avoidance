#ifndef AUV_CONTROL__AVOIDANCE_POLICY_HPP_
#define AUV_CONTROL__AVOIDANCE_POLICY_HPP_

#include <algorithm>
#include <array>
#include <cmath>

struct Pose2D
{
  double x;
  double y;
  double yaw;
};

class ApfPolicy
{
public:
  struct Output
  {
    std::array<double, 3> command;
    bool active;
    int side;
  };

  ApfPolicy(
    double k_r, double d0, double k_psi, double wz_min_turn,
    double v_y_max, double wz_max, double side_hysteresis,
    double v_max, double v_slow, double v_ref, double r_hi)
  : k_r_(k_r), d0_(d0), k_psi_(k_psi), wz_min_turn_(wz_min_turn),
    v_y_max_(v_y_max), wz_max_(wz_max), side_hysteresis_(side_hysteresis),
    v_max_(v_max), v_slow_(v_slow), v_ref_(v_ref), r_hi_(r_hi)
  {}

  Output compute(
    double goal_vx, double goal_vy, double goal_wz,
    bool has_valid_returns, double d_min, double d_front,
    double d_left, double d_right, double beta, double v_r, double R,
    double closest_x_body)
  {
    const bool active = has_valid_returns && closest_x_body > 0.0 && d_min < d0_;
    if (!active) {
      // Every new activation chooses its initial side again. Rear returns never update it.
      side_initialized_ = false;
      return {{goal_vx, goal_vy, goal_wz}, false, side_};
    }

    update_side(beta, d_left, d_right);
    const double approach = std::max(0.0, 1.0 / d_min - 1.0 / d0_);
    const double v_perp = clamp(
      k_r_ * approach * (1.0 + std::max(0.0, v_r) / v_ref_) * side_, v_y_max_);
    // Apply the speed floor BEFORE k_stop, exactly as specified by T12.
    const double v_limit = std::min(v_max_, std::max(v_slow_, v_max_ * (1.0 - R / r_hi_)));
    double v_par = std::min(goal_vx, v_limit);
    v_par *= std::max(0.0, std::min(1.0, (d_front - 0.25) / 0.10));

    double tie_break = 0.0;
    if (std::abs(beta) < 5.0 * 3.14159265358979323846 / 180.0) {
      tie_break = side_ * wz_min_turn_;
    }
    const double wz = clamp(-k_psi_ * beta + tie_break, wz_max_);
    return {{v_par, v_perp, wz}, true, side_};
  }

private:
  static double clamp(double value, double limit)
  {
    return std::max(-limit, std::min(limit, value));
  }

  void update_side(double beta, double d_left, double d_right)
  {
    const double dead_zone = 5.0 * 3.14159265358979323846 / 180.0;
    if (!side_initialized_) {
      if (std::abs(beta) >= dead_zone) {
        side_ = beta > 0.0 ? -1 : 1;
      } else {
        // Select the cleaner sector; indistinguishable clearances default left.
        side_ = d_right > d_left + 0.01 ? -1 : 1;
      }
    } else {
      const double this_side = side_ > 0 ? d_left : d_right;
      const double other_side = side_ > 0 ? d_right : d_left;
      if (other_side > this_side + side_hysteresis_) {
        side_ = -side_;
      }
    }
    side_initialized_ = true;
  }

  double k_r_;
  double d0_;
  double k_psi_;
  double wz_min_turn_;
  double v_y_max_;
  double wz_max_;
  double side_hysteresis_;
  double v_max_;
  double v_slow_;
  double v_ref_;
  double r_hi_;
  int side_{1};
  bool side_initialized_{false};
};

#endif  // AUV_CONTROL__AVOIDANCE_POLICY_HPP_
