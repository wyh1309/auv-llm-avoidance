#ifndef AUV_CONTROL__LIDAR_RETURNS_HPP_
#define AUV_CONTROL__LIDAR_RETURNS_HPP_

#include <cmath>

namespace auv_control
{
struct LidarReturn
{
  bool valid{false};
  double range{0.0};
  double x{0.0};
  double y{0.0};
  double beta{0.0};
};

// Range always belongs to the same beam as the transformed point and bearing.
struct LidarReturns
{
  LidarReturn closest;
  LidarReturn forward;

  void observe(double range, double range_min, double range_max, double x, double y)
  {
    if (!std::isfinite(range) || range < range_min || range > range_max) {
      return;
    }
    const LidarReturn point{true, range, x, y, std::atan2(y, x)};
    if (!closest.valid || range < closest.range) {
      closest = point;
    }
    if (x > 0.0 && (!forward.valid || range < forward.range)) {
      forward = point;
    }
  }
};
}  // namespace auv_control

#endif  // AUV_CONTROL__LIDAR_RETURNS_HPP_
