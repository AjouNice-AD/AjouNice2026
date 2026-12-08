#include <autoware/motion_velocity_planner/motion_velocity_planner_ros1_node.hpp>

#include <gtest/gtest.h>

#include <atomic>

namespace
{
TEST(MotionVelocityPlannerRos1Node, PreservesTrajectoryThroughEmptyOrderedResultSequence)
{
  ros::NodeHandle node;
  ros::NodeHandle planner_node("/mvp_transport_oracle");
  autoware::motion_velocity_planner::MotionVelocityPlannerRos1Node planner(planner_node);
  std::atomic<int> output_count{0};
  autoware_planning_msgs::Trajectory received;
  const auto subscriber = node.subscribe<autoware_planning_msgs::Trajectory>(
    "/mvp_transport_oracle/output/trajectory", 1,
    [&output_count, &received](const autoware_planning_msgs::TrajectoryConstPtr & message) {
      received = *message;
      ++output_count;
    });
  const auto publisher = node.advertise<autoware_planning_msgs::Trajectory>(
    "/mvp_transport_oracle/input/trajectory", 1, true);
  const auto odometry_publisher = node.advertise<nav_msgs::Odometry>(
    "/mvp_transport_oracle/input/odometry", 1, true);
  const auto acceleration_publisher = node.advertise<geometry_msgs::AccelWithCovarianceStamped>(
    "/mvp_transport_oracle/input/acceleration", 1, true);
  ros::AsyncSpinner spinner(1);
  spinner.start();
  nav_msgs::Odometry odometry;
  odometry.pose.pose.orientation.w = 1.0;
  odometry_publisher.publish(odometry);
  geometry_msgs::AccelWithCovarianceStamped acceleration;
  acceleration_publisher.publish(acceleration);
  autoware_planning_msgs::Trajectory input;
  input.header.frame_id = "map";
  input.header.stamp = ros::Time(42.0);
  autoware_planning_msgs::TrajectoryPoint first;
  first.pose.position.x = 1.0;
  first.longitudinal_velocity_mps = 5.0F;
  autoware_planning_msgs::TrajectoryPoint second;
  second.pose.position.x = 2.0;
  second.longitudinal_velocity_mps = 2.0F;
  input.points = {first, second};
  const auto deadline = ros::WallTime::now() + ros::WallDuration(2.0);
  while (ros::ok() && ros::WallTime::now() < deadline && output_count.load() == 0) {
    publisher.publish(input);
    ros::WallDuration(0.05).sleep();
  }
  if (output_count.load() != 1) {
    spinner.stop();
    ADD_FAILURE() << "MVP did not forward after odometry and acceleration became available";
    return;
  }
  EXPECT_EQ(received.header.frame_id, input.header.frame_id);
  EXPECT_EQ(received.header.stamp, input.header.stamp);
  if (received.points.size() != 2U) {
    spinner.stop();
    ADD_FAILURE() << "MVP changed the empty-module trajectory cardinality";
    return;
  }
  EXPECT_FLOAT_EQ(received.points[0].longitudinal_velocity_mps, 5.0F);
  EXPECT_FLOAT_EQ(received.points[1].longitudinal_velocity_mps, 2.0F);
  spinner.stop();
  (void)subscriber;
}

TEST(MotionVelocityPlannerRos1Node, RejectsUnavailableLaunchModuleWithoutRegisteringIt)
{
  ros::NodeHandle planner_node("/mvp_launch_module_oracle");
  XmlRpc::XmlRpcValue modules;
  modules.setSize(1);
  modules[0] = "autoware::motion_velocity_planner::MissingModule";
  planner_node.setParam("launch_modules", modules);
  autoware::motion_velocity_planner::MotionVelocityPlannerRos1Node planner(planner_node);
  EXPECT_TRUE(planner.hasLaunchModuleConfiguration());
  EXPECT_EQ(planner.loadedModuleCount(), 0U);
}

}  // namespace

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "motion_velocity_planner_ros1_node_test");
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
