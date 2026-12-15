#ifndef AUV_CONTROL__RISK_GATE_HPP_
#define AUV_CONTROL__RISK_GATE_HPP_

#include <algorithm>
#include <cmath>

namespace auv_control
{
namespace risk_gate
{

struct Parameters
{
  double d_safe{1.3};
  double w_d{1.0};
  double w_v{0.05};
  double w_e{0.05};
  double v_ref{0.3};
  double e_ref{0.2};
  double tau{2.0};
  double kappa{1.0};
  double sigma0{0.05};
  double gamma{0.2};
};

inline double predicted_clearance(double d_min, double v_r, double tau)
{
  return std::max(0.0, d_min - std::max(0.0, v_r) * tau);
}

inline double distance_term(double d_min, double v_r, const Parameters & p)
{
  return 1.0 - predicted_clearance(d_min, v_r, p.tau) / p.d_safe;
}

inline double closing_term(double v_r, const Parameters & p)
{
  return std::min(1.0, std::max(0.0, v_r) / p.v_ref);
}

inline double heading_term(double heading_error, double sigma, const Parameters & p)
{
  return std::min(1.0, std::max(0.0, std::abs(heading_error) - sigma) / p.e_ref);
}

inline double risk(
  double d_min, double v_r, double heading_error, double sigma, const Parameters & p)
{
  return p.w_d * distance_term(d_min, v_r, p) +
         p.w_v * closing_term(v_r, p) +
         p.w_e * heading_term(heading_error, sigma, p);
}

inline double sigma_base(double t_run, const Parameters & p)
{
  return p.sigma0 * std::exp(-p.gamma * t_run);
}

inline double sigma(double t_run, double r_prev, const Parameters & p)
{
  return sigma_base(t_run, p) * (1.0 + p.kappa * std::max(0.0, r_prev));
}

inline bool range_is_identifiable(double range_max, const Parameters & p)
{
  const double required = (1.0 + p.w_v + p.w_e) * p.d_safe + p.v_ref * p.tau;
  return range_max > required;
}

inline double range_identifiability_bound(const Parameters & p)
{
  return (1.0 + p.w_v + p.w_e) * p.d_safe + p.v_ref * p.tau;
}

inline bool cloud_admit(double current_risk, double r_cloud)
{
  return current_risk < r_cloud;
}

}  // namespace risk_gate
}  // namespace auv_control

#endif  // AUV_CONTROL__RISK_GATE_HPP_
