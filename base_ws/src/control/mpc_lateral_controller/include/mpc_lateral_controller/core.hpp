#ifndef MPC_LATERAL_CONTROLLER__CORE_HPP_
#define MPC_LATERAL_CONTROLLER__CORE_HPP_

#include "mpc_lateral_controller/pacejka.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mpc_lateral_controller
{

struct ReferencePoint
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double velocity_mps{0.0};
};

struct VehicleState
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double vx{0.0};
  double vy{0.0};  // Body-frame lateral velocity at the rear axle.
  double yaw_rate{0.0};
  bool vy_valid{true};
  double motion_sample_time_s{0.0};
  double motion_sample_yaw_rate{0.0};
  double motion_sample_age_s{0.0};
  std::optional<double> motion_sample_steering_rad{};
};

struct TireForceCurve
{
  std::vector<double> slip_rad;
  std::vector<double> force_n;
};

struct Settings
{
  std::string model{"kinematic"};
  int horizon_steps{30};
  int fine_steering_steps{0};
  int tail_block_steps{1};
  double prediction_dt_s{0.05};
  double control_dt_s{0.02};
  double wheelbase_m{3.0};
  double kinematic_forward_curvature_gain{1.0};
  double front_overhang_m{0.0};
  double max_steer_rad{0.6981317007977318};
  double max_steer_rate_radps{3.141592653589793};
  double steer_tau_s{0.0};
  double steer_delay_s{0.0};

  // Dynamic mode requires identified or explicitly configured physical parameters.
  double mass_kg{0.0};
  double lf_m{0.0};
  double lr_m{0.0};
  double iz_kgm2{0.0};
  double cf_nprad{0.0};
  double cr_nprad{0.0};
  double dynamic_min_speed_mps{5.0};
  // Keep the supported dynamic prefix when the preview later drops below its speed floor.
  bool mixed_speed_preview{false};
  // Effective yaw-moment arm for the linear bicycle. The slip geometry still uses lf/lr.
  double linear_body_yaw_moment_offset_m{0.0};

  TireForceCurve front_tire_lut;
  TireForceCurve rear_tire_lut;
  double tire_lut_min_speed_mps{0.0};
  double tire_lut_max_speed_mps{0.0};

  PacejkaParameters front_pacejka;
  PacejkaParameters rear_pacejka;
  double pacejka_min_speed_mps{0.0};
  double pacejka_max_speed_mps{0.0};
  bool pacejka_recover_warm_start{false};
  bool pacejka_linear_support_fallback{false};
  double pacejka_weight_steer{0.0};
  double pacejka_max_yaw_bias_radps2{0.0};
  // Adds offset * net lateral tire force to body yaw moment only.
  double pacejka_body_yaw_moment_offset_m{0.0};

  double weight_lateral{3.0};
  double weight_heading{2.0};
  double weight_front_lateral{0.0};
  double weight_steer{0.10};
  double weight_steer_rate{0.03};
  std::vector<double> steer_rate_weight_speed_mps;
  std::vector<double> steer_rate_weight_values;
  double weight_terminal{2.0};
  double solver_eps_abs{1e-5};
  double solver_eps_rel{1e-5};
  int solver_max_iter{300};
};

struct Result
{
  bool valid{false};
  double steering_rad{0.0};
  double target_x{0.0};
  double target_y{0.0};
  double target_yaw{0.0};
  double lateral_error_m{0.0};
  double heading_error_rad{0.0};
  double solver_ms{0.0};
  double update_ms{0.0};
  double total_ms{0.0};
  double qp_step_fraction{0.0};  // Fraction of the QP update applied on a valid tick.
  int iterations{0};
  int control_variables{0};
  int pacejka_anchor_retry{0};  // One-based index of the alternate anchor used for the QP.
  double pacejka_yaw_bias_radps2{0.0};
  std::string failure_reason;
  std::string solver_status;
  std::string active_model;
};

class Controller
{
public:
  explicit Controller(const Settings & settings);
  ~Controller();

  Controller(const Controller &) = delete;
  Controller & operator=(const Controller &) = delete;

  Result step(
    const std::vector<ReferencePoint> & reference, const VehicleState & state,
    double tick_dt_s, double solve_budget_s);
  void reset();

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace mpc_lateral_controller

#endif  // MPC_LATERAL_CONTROLLER__CORE_HPP_
