#ifndef AUV_CONTROL__AVOIDANCE_POLICY_HPP_
#define AUV_CONTROL__AVOIDANCE_POLICY_HPP_

#include <array>
#include <vector>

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
    // Absolute body-frame commands. The current skeleton deliberately returns zero.
    std::array<double, 3> command;
    bool active;
  };

  ApfPolicy(
    double k_r, double d0, double k_psi, double wz_min_turn,
    double v_y_max, double wz_max, double side_hysteresis)
  : k_r_(k_r), d0_(d0), k_psi_(k_psi), wz_min_turn_(wz_min_turn),
    v_y_max_(v_y_max), wz_max_(wz_max), side_hysteresis_(side_hysteresis)
  {}

  Output compute(
    const Pose2D & pose, const std::vector<double> & scan,
    bool has_valid_returns, double d_min, double d_front, double beta, double v_r,
    double dt, double R) const
  {
    (void)pose;
    (void)scan;
    (void)has_valid_returns;
    (void)d_min;
    (void)d_front;
    (void)beta;
    (void)v_r;
    (void)dt;
    (void)R;
    return {{0.0, 0.0, 0.0}, has_valid_returns && d_min < d0_};
  }

private:
  double k_r_;
  double d0_;
  double k_psi_;
  double wz_min_turn_;
  double v_y_max_;
  double wz_max_;
  double side_hysteresis_;
};

#endif  // AUV_CONTROL__AVOIDANCE_POLICY_HPP_
