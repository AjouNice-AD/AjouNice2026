#include "mpc_lateral_controller/core.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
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
