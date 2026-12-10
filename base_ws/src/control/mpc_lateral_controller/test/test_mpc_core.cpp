#include "mpc_lateral_controller/core.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace mpc_lateral_controller
{
namespace
{
std::vector<ReferencePoint> straight_reference(double speed = 8.0)
{
  std::vector<ReferencePoint> path;
  for (int i = 0; i <= 200; ++i) {
    path.push_back({0.5 * i, 0.0, 0.0, speed});
  }
  return path;
}

Settings synthetic_lut_settings()
{
  Settings settings;
  settings.model = "dynamic_lut";
  settings.mass_kg = 1900.0;
  settings.lf_m = 1.7;
  settings.lr_m = 1.3;
  settings.iz_kgm2 = 3000.0;
  settings.cf_nprad = 65000.0;
  settings.cr_nprad = 80000.0;
  settings.tire_lut_min_speed_mps = 5.0;
  settings.tire_lut_max_speed_mps = 15.0;
  settings.steer_tau_s = 0.02;
  settings.steer_delay_s = 0.03;
  settings.front_tire_lut = {{-0.2, -0.07, 0.0, 0.07, 0.2}, {-7000, -4750, 0, 4750, 7000}};
  settings.rear_tire_lut = {{-0.2, -0.07, 0.0, 0.07, 0.2}, {-7500, -5600, 0, 5600, 7500}};
  return settings;
}

Settings synthetic_pacejka_settings()
{
  Settings settings;
  settings.model = "dynamic_pacejka";
  settings.mass_kg = 1900.0;
  settings.lf_m = 1.7;
  settings.lr_m = 1.3;
  settings.iz_kgm2 = 3000.0;
  settings.pacejka_min_speed_mps = 5.0;
  settings.pacejka_max_speed_mps = 15.0;
  settings.steer_tau_s = 0.02;
  settings.steer_delay_s = 0.03;
  settings.front_pacejka = {8.0, 1.3, 6500.0, -0.2, -0.20, 0.18};
  settings.rear_pacejka = {9.0, 1.3, 6800.0, 0.2, -0.18, 0.20};
  return settings;
}

TEST(MpcCore, UsesTheCorrectSteeringSignAndInitialRateLimit)
{
  Settings settings;
  settings.max_steer_rate_radps = 0.5;
  Controller controller(settings);
  const auto path = straight_reference();

  VehicleState state{5.0, 0.8, 0.0, 8.0, 0.0, 0.0};
  const auto left = controller.step(path, state, 0.02, 0.06);
  ASSERT_TRUE(left.valid) << left.failure_reason;
  EXPECT_GT(left.lateral_error_m, 0.0);
  EXPECT_LT(left.steering_rad, 0.0);
  EXPECT_LE(std::abs(left.steering_rad), 0.0101);

  controller.reset();
  state.y = -state.y;
  const auto right = controller.step(path, state, 0.02, 0.06);
  ASSERT_TRUE(right.valid) << right.failure_reason;
  EXPECT_NEAR(right.steering_rad, -left.steering_rad, 1e-4);
}

TEST(MpcCore, CalibratesTheForwardKinematicCurvatureResponse)
{
  constexpr double radius = 20.0;
  std::vector<ReferencePoint> curve;
  for (int i = 0; i <= 120; ++i) {
    const double angle = i * 0.01;
    curve.push_back({radius * std::sin(angle), radius * (1.0 - std::cos(angle)), angle, 4.0});
  }
  const auto & pose = curve[20];
  auto settings = synthetic_lut_settings();
  settings.model = "dynamic";
  settings.dynamic_min_speed_mps = 6.0;
  settings.steer_delay_s = 0.0;
  settings.steer_tau_s = 0.0;
  settings.max_steer_rate_radps = 15.0;
  const VehicleState state{pose.x, pose.y, 0.20, 4.0, 0.0, 0.0};
  const auto original = Controller(settings).step(curve, state, 0.02, 0.060);
  settings.kinematic_forward_curvature_gain = 0.75;
  const auto calibrated = Controller(settings).step(curve, state, 0.02, 0.060);
  ASSERT_TRUE(original.valid) << original.failure_reason;
  ASSERT_TRUE(calibrated.valid) << calibrated.failure_reason;
  EXPECT_EQ(calibrated.active_model, "kinematic");
  EXPECT_GT(calibrated.steering_rad, original.steering_rad);

  settings.model = "kinematic";
  settings.wheelbase_m = 4.0;
  settings.kinematic_forward_curvature_gain = 1.0;
  const auto equivalent = Controller(settings).step(curve, state, 0.02, 0.060);
  ASSERT_TRUE(equivalent.valid) << equivalent.failure_reason;
  EXPECT_NEAR(calibrated.steering_rad, equivalent.steering_rad, settings.solver_eps_abs);
  settings.kinematic_forward_curvature_gain = 0.0;
  EXPECT_THROW(Controller{settings}, std::invalid_argument);
}

TEST(MpcCore, KeepsThePreviewWhileReducingTheNumberOfSteeringVariables)
{
  Settings settings;
  settings.fine_steering_steps = 10;
  settings.tail_block_steps = 2;
  Controller controller(settings);
  const auto output = controller.step(
    straight_reference(), VehicleState{5.0, 0.0, 0.0, 8.0, 0.0, 0.0}, 0.02, 0.06);
  ASSERT_TRUE(output.valid) << output.failure_reason;
  EXPECT_EQ(output.control_variables, 20);
  EXPECT_NEAR(output.steering_rad, 0.0, 1e-4);
}

TEST(MpcCore, UsesCalibratedYawArmsInTheLinearBicycle)
{
  constexpr double radius = 35.0;
  constexpr double speed = 14.5;
  std::vector<ReferencePoint> path;
  for (int i = 0; i <= 120; ++i) {
    const double angle = i * 0.01;
    path.push_back({radius * std::sin(angle), radius * (1.0 - std::cos(angle)), angle, speed});
  }
  const auto & pose = path[20];
  const VehicleState state{pose.x, pose.y, 0.20, speed, 0.0, speed / radius, true};
  auto settings = synthetic_lut_settings();
  settings.model = "dynamic";
  settings.max_steer_rate_radps = 20.0;
  settings.weight_steer = 2.0;
  settings.weight_lateral = 0.0001;
  settings.weight_heading = 0.0001;
  settings.weight_terminal = 0.0001;
  settings.weight_steer_rate = 0.0001;
  const auto original = Controller(settings).step(path, state, 0.02, 0.06);
  settings.linear_body_yaw_moment_offset_m = -0.84;
  const auto calibrated = Controller(settings).step(path, state, 0.02, 0.06);
  ASSERT_TRUE(original.valid) << original.failure_reason;
  ASSERT_TRUE(calibrated.valid) << calibrated.failure_reason;
  EXPECT_EQ(calibrated.active_model, "dynamic");
  EXPECT_GT(calibrated.steering_rad, original.steering_rad);

  settings.linear_body_yaw_moment_offset_m = -settings.lf_m;
  EXPECT_THROW(Controller{settings}, std::invalid_argument);
}

TEST(MpcCore, WeightsTheSignedFrontBumperErrorWhenEnabled)
{
  Settings settings;
  settings.horizon_steps = 10;
  settings.weight_heading = 0.0;
  const auto path = straight_reference(3.0);
  const VehicleState state{5.0, -0.10, 0.05, 3.0, 0.0, 0.0};
  const auto baseline = Controller(settings).step(path, state, 0.02, 0.06);
  ASSERT_TRUE(baseline.valid) << baseline.failure_reason;
  EXPECT_GT(baseline.steering_rad, 0.0);

  settings.front_overhang_m = 0.845;
  const auto disabled = Controller(settings).step(path, state, 0.02, 0.06);
  ASSERT_TRUE(disabled.valid) << disabled.failure_reason;
  EXPECT_NEAR(disabled.steering_rad, baseline.steering_rad, settings.solver_eps_abs);

  settings.weight_front_lateral = 3.0;
  const auto enabled = Controller(settings).step(path, state, 0.02, 0.06);
  ASSERT_TRUE(enabled.valid) << enabled.failure_reason;
  EXPECT_LT(enabled.steering_rad, 0.0);
  settings.front_overhang_m = 0.0;
  EXPECT_THROW(Controller{settings}, std::invalid_argument);
}

TEST(MpcCore, InterpolatesTheSteeringRateCostWithoutChangingTheSolverConstraints)
{
  Settings schedule;
  schedule.steer_rate_weight_speed_mps = {7.0, 11.0};
  schedule.steer_rate_weight_values = {0.1, 6.1};
  const double speeds[] = {5.0, 7.0, 9.0, 11.0, 13.0};
  const double weights[] = {0.1, 0.1, 3.1, 6.1, 6.1};
  for (int i = 0; i < 5; ++i) {
    Settings fixed;
    fixed.weight_steer_rate = weights[i];
    Controller baseline(fixed);
    Controller candidate(schedule);
    const auto path = straight_reference(speeds[i]);
    const VehicleState state{5.0, 0.25, 0.0, speeds[i], 0.0, 0.0};
    const auto expected = baseline.step(path, state, 0.02, 0.06);
    const auto scheduled = candidate.step(path, state, 0.02, 0.06);
    ASSERT_TRUE(expected.valid) << expected.failure_reason;
    ASSERT_TRUE(scheduled.valid) << scheduled.failure_reason;
    EXPECT_NEAR(expected.steering_rad, scheduled.steering_rad, fixed.solver_eps_abs);
  }

  schedule.steer_rate_weight_speed_mps = {9.0, 8.0};
  EXPECT_THROW(Controller{schedule}, std::invalid_argument);
  schedule.steer_rate_weight_speed_mps = {7.0, 8.0, 9.0};
  EXPECT_THROW(Controller{schedule}, std::invalid_argument);
}

TEST(MpcCore, UsesDynamicStatesOnlyWhereTheyAreAvailable)
{
  Settings settings;
  settings.model = "dynamic";
  // Synthetic plant parameters for exercising both model branches.
  settings.mass_kg = 1900.0;
  settings.lf_m = 1.7;
  settings.lr_m = 1.3;
  settings.iz_kgm2 = 3000.0;
  settings.cf_nprad = 105000.0;
  settings.cr_nprad = 125000.0;
  Controller controller(settings);

  VehicleState state{5.0, 0.3, 0.0, 8.0, 0.0, 0.0};
  const auto dynamic = controller.step(straight_reference(), state, 0.02, 0.06);
  ASSERT_TRUE(dynamic.valid) << dynamic.failure_reason;
  EXPECT_EQ(dynamic.active_model, "dynamic");
  EXPECT_LT(dynamic.steering_rad, 0.0);

  controller.reset();
  state.vy_valid = false;
  const auto unobserved = controller.step(straight_reference(), state, 0.02, 0.06);
  ASSERT_TRUE(unobserved.valid) << unobserved.failure_reason;
  EXPECT_EQ(unobserved.active_model, "kinematic");

  controller.reset();
  state.vy_valid = true;
  state.vx = 2.0;
  const auto slow = controller.step(straight_reference(2.0), state, 0.02, 0.06);
  ASSERT_TRUE(slow.valid) << slow.failure_reason;
  EXPECT_EQ(slow.active_model, "kinematic");
}

TEST(MpcCore, RejectsAnExpiredBudgetAndNonfiniteState)
{
  Controller controller(Settings{});
  const auto path = straight_reference();
  VehicleState state{5.0, 0.0, 0.0, 8.0, 0.0, 0.0};
  EXPECT_FALSE(controller.step(path, state, 0.02, 0.0).valid);
  state.yaw = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(controller.step(path, state, 0.02, 0.06).valid);
}

TEST(MpcCore, LutRequiresExplicitCalibratedSpeedAndRestoringSignedCurves)
{
  auto settings = synthetic_lut_settings();
  settings.tire_lut_max_speed_mps = 0.0;
  EXPECT_THROW(Controller{settings}, std::invalid_argument);

  settings = synthetic_lut_settings();
  settings.front_tire_lut.slip_rad[1] = settings.front_tire_lut.slip_rad[0];
  EXPECT_THROW(Controller{settings}, std::invalid_argument);

  settings = synthetic_lut_settings();
  settings.rear_tire_lut.force_n = {7500, 5600, 0, -5600, -7500};
  EXPECT_THROW(Controller{settings}, std::invalid_argument);
}

TEST(MpcCore, UsesNonlinearLutWithActuatorAndLeavesLowSpeedToKinematic)
{
  Settings settings = synthetic_lut_settings();
  Controller controller(settings);
  VehicleState state{5.0, 0.15, 0.01, 8.0, 0.0, 0.0};
  double previous = 0.0;
  for (int tick = 0; tick < 5; ++tick) {
    const auto output = controller.step(straight_reference(), state, 0.02, 0.06);
    ASSERT_TRUE(output.valid) << output.failure_reason;
    EXPECT_EQ(output.active_model, "dynamic_lut");
    EXPECT_LT(output.steering_rad, 0.0);
    EXPECT_LE(std::abs(output.steering_rad - previous), 0.02 * settings.max_steer_rate_radps);
    previous = output.steering_rad;
    state.x += state.vx * 0.02;
  }

  controller.reset();
  state.vx = 2.0;
  const auto slow = controller.step(straight_reference(2.0), state, 0.02, 0.06);
  ASSERT_TRUE(slow.valid) << slow.failure_reason;
  EXPECT_EQ(slow.active_model, "kinematic");
}

TEST(MpcCore, LutRejectsUnsupportedSpeedSlipAndFutureCommand)
{
  auto settings = synthetic_lut_settings();
  Controller controller(settings);
  VehicleState state{5.0, 0.0, 0.0, 16.0, 0.0, 0.0};
  auto output = controller.step(straight_reference(16.0), state, 0.02, 0.06);
  EXPECT_FALSE(output.valid);
  EXPECT_EQ(output.failure_reason, "tire_lut_speed_outside_support");

  state.vx = 8.0;
  state.vy = 4.0;
  state.vy_valid = false;
  output = controller.step(straight_reference(), state, 0.02, 0.06);
  EXPECT_FALSE(output.valid);
  EXPECT_EQ(output.failure_reason, "tire_lut_state_unavailable");

  state.vy_valid = true;
  output = controller.step(straight_reference(), state, 0.02, 0.06);
  EXPECT_FALSE(output.valid);
  EXPECT_EQ(output.failure_reason, "tire_lut_nominal_outside_support");

  settings.front_tire_lut = {{-0.004, 0.0, 0.004}, {-260.0, 0.0, 260.0}};
  Controller narrow(settings);
  state.y = 0.8;
  state.vy = 0.0;
  output = narrow.step(straight_reference(), state, 0.02, 0.06);
  EXPECT_FALSE(output.valid);
  EXPECT_EQ(output.failure_reason, "tire_lut_solution_outside_support");
}

TEST(MpcCore, PacejkaUsesMeasuredSlipLimitsAndAnalyticRestoringSlope)
{
  const auto p = synthetic_pacejka_settings().front_pacejka;
  const detail::PacejkaTireForce axle(p);
  const auto zero = axle.at(0.0);
  ASSERT_TRUE(zero);
  EXPECT_DOUBLE_EQ(zero->force, 0.0);
  EXPECT_DOUBLE_EQ(zero->slope, p.b_per_rad * p.c * p.d_n);

  constexpr double h = 1e-6;
  for (const double slip : {-0.15, -0.05, 0.05, 0.15}) {
    const auto sample = axle.at(slip);
    ASSERT_TRUE(sample);
    const double x = p.b_per_rad * slip;
    EXPECT_NEAR(sample->force, p.d_n * std::sin(p.c * std::atan(x - p.e * (x - std::atan(x)))), 1e-9);
    EXPECT_GT(sample->force * slip, 0.0);
    const auto right = axle.at(slip + h);
    const auto left = axle.at(slip - h);
    ASSERT_TRUE(right && left);
    EXPECT_NEAR(sample->slope, (right->force - left->force) / (2.0 * h), 1e-3);
  }
  EXPECT_TRUE(axle.at(p.min_slip_rad));
  EXPECT_TRUE(axle.at(p.max_slip_rad));
  EXPECT_FALSE(axle.at(p.min_slip_rad - h));
  EXPECT_FALSE(axle.at(p.max_slip_rad + h));
  EXPECT_FALSE(axle.at(std::numeric_limits<double>::quiet_NaN()));
}

TEST(MpcCore, PacejkaRequiresUsableAxleParametersAndCalibratedSpeed)
{
  auto settings = synthetic_pacejka_settings();
  settings.pacejka_max_speed_mps = settings.dynamic_min_speed_mps;
  EXPECT_THROW(Controller{settings}, std::invalid_argument);

  settings = synthetic_pacejka_settings();
  settings.front_pacejka.b_per_rad = 0.0;
  EXPECT_THROW(Controller{settings}, std::invalid_argument);

  settings = synthetic_pacejka_settings();
  settings.rear_pacejka.e = 1.5;
  EXPECT_THROW(Controller{settings}, std::invalid_argument);
}

TEST(MpcCore, UsesPacejkaWithActuatorAndLeavesLowSpeedToKinematic)
{
  const auto settings = synthetic_pacejka_settings();
  Controller controller(settings);
  VehicleState state{5.0, 0.15, 0.01, 8.0, 0.0, 0.0};
  const auto path = straight_reference();
  double previous = 0.0;
  for (int tick = 0; tick < 5; ++tick) {
    const auto output = controller.step(path, state, 0.02, 0.06);
    ASSERT_TRUE(output.valid) << output.failure_reason;
    EXPECT_EQ(output.active_model, "dynamic_pacejka");
    EXPECT_DOUBLE_EQ(output.qp_step_fraction, 1.0);
    EXPECT_LT(output.steering_rad, 0.0);
    EXPECT_LE(std::abs(output.steering_rad - previous), 0.02 * settings.max_steer_rate_radps);
    previous = output.steering_rad;
    state.x += state.vx * 0.02;
  }

  controller.reset();
  state.vx = 2.0;
  const auto slow = controller.step(straight_reference(2.0), state, 0.02, 0.06);
  ASSERT_TRUE(slow.valid) << slow.failure_reason;
  EXPECT_EQ(slow.active_model, "kinematic");
}

TEST(MpcCore, MixedSpeedPreviewKeepsPacejkaOnlyForTheSupportedPrefix)
{
  auto settings = synthetic_pacejka_settings();
  auto path = straight_reference(6.0);
  for (auto & point : path) {
    if (point.x >= 6.0) {
      point.velocity_mps = 2.0;
    }
  }
  VehicleState state{5.0, 0.05, 0.005, 6.0, 0.0, 0.0};

  const auto standard = Controller(settings).step(path, state, 0.02, 0.06);
  ASSERT_TRUE(standard.valid) << standard.failure_reason;
  EXPECT_EQ(standard.active_model, "kinematic");

  settings.mixed_speed_preview = true;
  const auto mixed = Controller(settings).step(path, state, 0.02, 0.06);
  ASSERT_TRUE(mixed.valid) << mixed.failure_reason;
  EXPECT_EQ(mixed.active_model, "dynamic_pacejka");
  EXPECT_LT(mixed.steering_rad, 0.0);

  // An unsupported first-stage slip still fails even with a kinematic tail.
  state.vy = 2.0;
  const auto unsupported = Controller(settings).step(path, state, 0.02, 0.06);
  EXPECT_FALSE(unsupported.valid);
  EXPECT_EQ(unsupported.failure_reason, "pacejka_nominal_outside_support");

  state.vx = 2.0;
  const auto slow = Controller(settings).step(path, state, 0.02, 0.06);
  ASSERT_TRUE(slow.valid) << slow.failure_reason;
  EXPECT_EQ(slow.active_model, "kinematic");
}

TEST(MpcCore, PacejkaRejectsUnsupportedSpeedStateAndInitialSlip)
{
  auto settings = synthetic_pacejka_settings();
  Controller controller(settings);
  VehicleState state{5.0, 0.0, 0.0, 16.0, 0.0, 0.0};
  auto output = controller.step(straight_reference(16.0), state, 0.02, 0.06);
  EXPECT_FALSE(output.valid);
  EXPECT_EQ(output.failure_reason, "pacejka_speed_outside_support");

  state.vx = 8.0;
  state.vy = 2.0;
  state.vy_valid = false;
  const auto path = straight_reference();
  output = controller.step(path, state, 0.02, 0.06);
  EXPECT_FALSE(output.valid);
  EXPECT_EQ(output.failure_reason, "pacejka_state_unavailable");

  state.vy_valid = true;
  output = controller.step(path, state, 0.02, 0.06);
  EXPECT_FALSE(output.valid);
  EXPECT_EQ(output.failure_reason, "pacejka_nominal_outside_support");
  EXPECT_TRUE(output.solver_status.empty());

  settings.pacejka_recover_warm_start = true;
  output = Controller(settings).step(path, state, 0.02, 0.06);
  EXPECT_FALSE(output.valid);
  EXPECT_EQ(output.failure_reason, "pacejka_nominal_outside_support");
  EXPECT_TRUE(output.solver_status.empty());
  EXPECT_EQ(output.pacejka_anchor_retry, 0);
}

TEST(MpcCore, PacejkaReportsLinearSupportFallbackAndReturnsToNonlinearAfterRecovery)
{
  auto settings = synthetic_pacejka_settings();
  settings.cf_nprad = 80000.0;
  settings.cr_nprad = 80000.0;
  settings.pacejka_linear_support_fallback = true;
  Controller controller(settings);
  const auto path = straight_reference();
  VehicleState state{5.0, 0.0, 0.0, 8.0, 2.0, 0.0};
  const auto fallback = controller.step(path, state, 0.02, 0.06);
  ASSERT_TRUE(fallback.valid) << fallback.failure_reason;
  EXPECT_EQ(fallback.active_model, "dynamic");
  EXPECT_LE(std::abs(fallback.steering_rad), 0.02 * settings.max_steer_rate_radps);

  state.vy = 0.0;
  const auto recovered = controller.step(path, state, 0.02, 0.06);
  ASSERT_TRUE(recovered.valid) << recovered.failure_reason;
  EXPECT_EQ(recovered.active_model, "dynamic_pacejka");
  EXPECT_LE(std::abs(recovered.steering_rad - fallback.steering_rad),
    0.02 * settings.max_steer_rate_radps);

  state.vy_valid = false;
  const auto invalid = controller.step(path, state, 0.02, 0.06);
  EXPECT_FALSE(invalid.valid);
  EXPECT_EQ(invalid.failure_reason, "pacejka_state_unavailable");
}

TEST(MpcCore, PacejkaCanRecoverAnUnsupportedFutureWarmStartWithoutRelaxingLimits)
{
  auto settings = synthetic_pacejka_settings();
  settings.front_pacejka.min_slip_rad = -0.03;
  settings.front_pacejka.max_slip_rad = 0.03;
  Controller original(settings);
  settings.pacejka_recover_warm_start = true;
  Controller candidate(settings);
  const auto path = straight_reference();
  const VehicleState first_state{5.0, 0.4, 0.0, 8.0, 0.0, 0.0};
  const auto original_first = original.step(path, first_state, 0.02, 0.06);
  const auto candidate_first = candidate.step(path, first_state, 0.02, 0.06);
  ASSERT_TRUE(original_first.valid) << original_first.failure_reason;
  ASSERT_TRUE(candidate_first.valid) << candidate_first.failure_reason;
  EXPECT_DOUBLE_EQ(candidate_first.steering_rad, original_first.steering_rad);
  EXPECT_EQ(candidate_first.pacejka_anchor_retry, 0);

  // The first command has not passed the 30 ms actuator delay at the second tick.
  const VehicleState second_state{5.16, 0.4, 0.0, 8.0, 0.16, 0.01};
  const double front_slip = -std::atan2(
    second_state.vy + settings.wheelbase_m * second_state.yaw_rate, second_state.vx);
  ASSERT_GT(front_slip, settings.front_pacejka.min_slip_rad);
  ASSERT_LT(front_slip, settings.front_pacejka.max_slip_rad);

  const auto rejected = original.step(path, second_state, 0.02, 0.06);
  EXPECT_FALSE(rejected.valid);
  EXPECT_EQ(rejected.failure_reason, "pacejka_nominal_outside_support");
  EXPECT_TRUE(rejected.solver_status.empty());

  const auto recovered = candidate.step(path, second_state, 0.02, 0.06);
  ASSERT_TRUE(recovered.valid) << recovered.failure_reason;
  EXPECT_EQ(recovered.active_model, "dynamic_pacejka");
  EXPECT_EQ(recovered.solver_status, "solved");
  EXPECT_EQ(recovered.pacejka_anchor_retry, 1);
  EXPECT_GT(recovered.qp_step_fraction, 0.0);
  EXPECT_LE(std::abs(recovered.steering_rad), settings.max_steer_rad);
  EXPECT_LE(std::abs(recovered.steering_rad - candidate_first.steering_rad),
    0.02 * settings.max_steer_rate_radps);
}

TEST(MpcCore, PacejkaYawBiasUsesFreshMeasurementsAndResetsAcrossGaps)
{
  auto settings = synthetic_pacejka_settings();
  settings.front_pacejka = {0.8, 1.3, 1000.0, 0.0, -0.6, 0.6};
  settings.rear_pacejka = settings.front_pacejka;
  settings.pacejka_max_yaw_bias_radps2 = 0.15;
  Controller controller(settings);
  const auto path = straight_reference();
  VehicleState state{5.0, 0.0, 0.0, 8.0, 0.0, 0.0};
  for (int tick = 0; tick < 25; ++tick) {
    state.motion_sample_time_s = 1.0 + 0.02 * tick;
    state.motion_sample_yaw_rate = -0.04 * tick;
    const auto output = controller.step(path, state, 0.02, 0.06);
    ASSERT_TRUE(output.valid) << output.failure_reason;
    if (tick < 10) {
      EXPECT_DOUBLE_EQ(output.pacejka_yaw_bias_radps2, 0.0);
    }
    if (tick >= 15) {
      EXPECT_DOUBLE_EQ(output.pacejka_yaw_bias_radps2, -0.15);
    }
    state.x += 0.16;
  }
  state.motion_sample_yaw_rate = 0.5;
  EXPECT_DOUBLE_EQ(controller.step(path, state, 0.02, 0.06).pacejka_yaw_bias_radps2, -0.15);
  state.motion_sample_time_s += 0.10;
  EXPECT_DOUBLE_EQ(controller.step(path, state, 0.02, 0.06).pacejka_yaw_bias_radps2, 0.0);
}

TEST(MpcCore, PacejkaYawObserverUsesMeasuredWheelWhenAvailable)
{
  auto settings = synthetic_pacejka_settings();
  settings.pacejka_max_yaw_bias_radps2 = 0.25;
  Controller estimated(settings);
  Controller measured(settings);
  VehicleState state{5.0, 0.0, 0.0, 8.0, 0.0, 0.0};
  const auto path = straight_reference();
  Result latest;
  for (int tick = 0; tick < 20; ++tick) {
    state.motion_sample_time_s = 1.0 + 0.02 * tick;
    auto wheel_state = state;
    wheel_state.motion_sample_steering_rad = 0.02;
    const auto base = estimated.step(path, state, 0.02, 0.06);
    latest = measured.step(path, wheel_state, 0.02, 0.06);
    ASSERT_TRUE(base.valid) << base.failure_reason;
    ASSERT_TRUE(latest.valid) << latest.failure_reason;
    EXPECT_NEAR(base.pacejka_yaw_bias_radps2, 0.0, 1e-10);
    state.x += 0.16;
  }
  EXPECT_LT(latest.pacejka_yaw_bias_radps2, -0.01);
}

TEST(MpcCore, PacejkaBacktracksToASupportedSteeringSequence)
{
  auto settings = synthetic_pacejka_settings();
  settings.front_pacejka.min_slip_rad = -0.004;
  settings.front_pacejka.max_slip_rad = 0.004;
  settings.max_steer_rad = 0.020;
  settings.max_steer_rate_radps = 0.20;
  settings.fine_steering_steps = 5;
  settings.tail_block_steps = 3;
  Controller controller(settings);
  const auto path = straight_reference();
  VehicleState state{5.0, 0.8, 0.0, 8.0, 0.0, 0.0};
  double previous = 0.0;
  for (int tick = 0; tick < 5; ++tick) {
    const auto output = controller.step(path, state, 0.02, 0.06);
    ASSERT_TRUE(output.valid) << output.failure_reason;
    EXPECT_EQ(output.solver_status, "solved");
    if (tick == 0) {
      EXPECT_GT(output.qp_step_fraction, 0.0);
      EXPECT_LT(output.qp_step_fraction, 1.0);
      EXPECT_LT(output.steering_rad, 0.0);
    }
    EXPECT_LE(std::abs(output.steering_rad), settings.max_steer_rad);
    EXPECT_LE(output.steering_rad, previous + 0.02 * settings.max_steer_rate_radps);
    EXPECT_GE(output.steering_rad, previous - 0.02 * settings.max_steer_rate_radps);
    previous = output.steering_rad;
    state.x += state.vx * 0.02;
  }
}

TEST(MpcCore, PacejkaReportsAnUnchangedAnchorWhenNoPositiveStepIsSupported)
{
  auto settings = synthetic_pacejka_settings();
  settings.front_pacejka.min_slip_rad = -1e-10;
  settings.front_pacejka.max_slip_rad = 1e-10;
  Controller controller(settings);
  const VehicleState state{5.0, 0.8, 0.0, 8.0, 0.0, 0.0};
  const auto path = straight_reference();
  const auto output = controller.step(path, state, 0.02, 0.06);
  ASSERT_TRUE(output.valid) << output.failure_reason;
  EXPECT_EQ(output.solver_status, "solved");
  EXPECT_DOUBLE_EQ(output.qp_step_fraction, 0.0);
  EXPECT_DOUBLE_EQ(output.steering_rad, 0.0);

  const auto expired = controller.step(path, state, 0.02, 1e-15);
  EXPECT_FALSE(expired.valid);
  EXPECT_EQ(expired.failure_reason, "assembly_deadline");
}

TEST(MpcCore, ReducesStraightLineOffsetInAClosedLoopKinematicPlant)
{
  const Settings settings;
  Controller controller(settings);
  const auto path = straight_reference();
  VehicleState state{5.0, 0.6, 0.0, 8.0, 0.0, 0.0};
  double previous_steering = 0.0;
  constexpr double dt = 0.02;
  for (int tick = 0; tick < 250; ++tick) {
    const auto output = controller.step(path, state, dt, 0.06);
    ASSERT_TRUE(output.valid) << "tick " << tick << ": " << output.failure_reason;
    EXPECT_LE(std::abs(output.steering_rad), settings.max_steer_rad + 1e-4);
    EXPECT_LE(
      std::abs(output.steering_rad - previous_steering),
      settings.max_steer_rate_radps * dt + 1e-4);
    state.x += state.vx * std::cos(state.yaw) * dt;
    state.y += state.vx * std::sin(state.yaw) * dt;
    state.yaw_rate = state.vx * std::tan(output.steering_rad) / settings.wheelbase_m;
    state.yaw += state.yaw_rate * dt;
    previous_steering = output.steering_rad;
  }
  EXPECT_NEAR(state.y, 0.0, 0.05);
}

}  // namespace
}  // namespace mpc_lateral_controller

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
