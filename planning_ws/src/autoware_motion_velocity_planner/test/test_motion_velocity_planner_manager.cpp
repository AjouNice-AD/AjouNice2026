#include <autoware/motion_velocity_planner/motion_velocity_planner_manager.hpp>

#include <gtest/gtest.h>

TEST(MotionVelocityPlannerManager, UnavailablePluginIsRejectedWithoutAnEmptyRegistration)
{
  ros::NodeHandle node("/mvp_plugin_manager_oracle");
  autoware::motion_velocity_planner::MotionVelocityPlannerManager manager;
  EXPECT_FALSE(manager.launchModule(node, "autoware::motion_velocity_planner::MissingModule"));
  EXPECT_EQ(manager.size(), 0U);
  const auto & required = manager.requiredSubscriptions();
  EXPECT_FALSE(required.traffic_signals);
  EXPECT_FALSE(required.predicted_objects);
  EXPECT_FALSE(required.occupancy_grid_map);
  EXPECT_FALSE(required.no_ground_pointcloud);
}

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "motion_velocity_planner_manager_test");
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
