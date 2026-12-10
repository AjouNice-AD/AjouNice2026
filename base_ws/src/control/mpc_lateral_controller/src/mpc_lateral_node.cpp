#include "mpc_lateral_controller/core.hpp"

#include <autoware_planning_msgs/Trajectory.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <morai_msgs/EgoVehicleStatus.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>
#include <std_msgs/String.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace mpc_lateral_controller
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kMilliseconds = 1000.0;
constexpr double kVyMinUpdateIntervalS = 0.003;
constexpr double kVyMinBaselineS = 0.035;
constexpr std::size_t kVyHistoryCapacity = 16;
constexpr double kGyroToOdometryMaxAgeS = 0.05;
constexpr double kNativeHoldAtOdometryS = 0.08;
constexpr double kNativeMaxAtCommandS = 0.10;
constexpr double kYawObservationMaxAgeS = 0.10;
constexpr double kGyroWheelMaxSeparationS = 0.015;

std::string normalizedFrame(const std::string & frame)
{
  const auto first = frame.find_first_not_of('/');
  return first == std::string::npos ? std::string{} : frame.substr(first);
}

bool validPose(const geometry_msgs::Pose & pose, double & yaw)
{
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  const double norm_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (
    !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    !std::isfinite(norm_squared) || norm_squared < 1e-12)
  {
    return false;
  }
  yaw = std::atan2(
    2.0 * (q.w * q.z + q.x * q.y), norm_squared - 2.0 * (q.y * q.y + q.z * q.z));
  return std::isfinite(yaw);
}

bool freshSource(
  const ros::Time & now, const ros::Time & stamp, double timeout_s, double future_tolerance_s)
{
  if (now.isZero() || stamp.isZero()) {
    return false;
  }
  const double age = (now - stamp).toSec();
  return age <= timeout_s && age >= -future_tolerance_s;
}

bool positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}
}  // namespace

class MpcLateralNode
{
public:
  MpcLateralNode() : private_nh_("~")
  {
    readParameters();
    controller_ = std::make_unique<Controller>(settings_);

    ros::NodeHandle & output = shadow_ ? private_nh_ : nh_;
    steer_pub_ = output.advertise<std_msgs::Float64>(
      shadow_ ? "shadow/steering" : steering_topic_, 1);
    valid_pub_ = output.advertise<std_msgs::Bool>(
      shadow_ ? "shadow/controller_valid" : valid_topic_, 1);
    failure_pub_ = output.advertise<std_msgs::String>(
      shadow_ ? "shadow/failure_reason" : failure_topic_, 1);
    target_pub_ = output.advertise<geometry_msgs::PoseStamped>(
      shadow_ ? "shadow/target_point" : target_topic_, 1);
    timing_message_.data.reserve(19);
    timing_pub_ = private_nh_.advertise<std_msgs::Float64MultiArray>("debug/timing", 10);
    status_pub_ = private_nh_.advertise<std_msgs::String>("debug/solver_status", 10);
    model_pub_ = private_nh_.advertise<std_msgs::String>("debug/active_model", 10);
    lateral_error_pub_ = private_nh_.advertise<std_msgs::Float64>("debug/lateral_error", 10);
    heading_error_pub_ = private_nh_.advertise<std_msgs::Float64>("debug/heading_error", 10);
    estimated_vy_pub_ = private_nh_.advertise<std_msgs::Float64>("debug/estimated_vy", 10);
    estimated_vy_valid_pub_ = private_nh_.advertise<std_msgs::Bool>("debug/estimated_vy_valid", 10);

    trajectory_sub_ = nh_.subscribe(
      trajectory_topic_, 1, &MpcLateralNode::trajectoryCallback, this,
      ros::TransportHints().tcpNoDelay());
    if (settings_.pacejka_max_yaw_bias_radps2 > 0.0 || use_native_cg_hold_) {
      gyro_sub_ = nh_.subscribe(morai_gyro_topic_, 16, &MpcLateralNode::gyroCallback, this,
        ros::TransportHints().tcpNoDelay());
      if (use_morai_wheel_feedback_ || use_native_cg_hold_) {
        wheel_sub_ = nh_.subscribe(morai_ego_topic_, 16, &MpcLateralNode::wheelCallback, this,
          ros::TransportHints().tcpNoDelay());
      }
    }
    if (use_native_cg_hold_) {
      native_status_pub_ = private_nh_.advertise<std_msgs::String>("debug/native_motion_source", 10);
      native_age_pub_ = private_nh_.advertise<std_msgs::Float64>("debug/native_motion_age_ms", 10);
    }
    state_sub_ = nh_.subscribe(
      state_topic_, 4, &MpcLateralNode::stateCallback, this,
      ros::TransportHints().tcpNoDelay());
    timer_ = nh_.createSteadyTimer(
      ros::WallDuration(settings_.control_dt_s), &MpcLateralNode::tick, this);

    ROS_INFO_STREAM(
      "MPC lateral " << (shadow_ ? "shadow" : "control") << " model=" << settings_.model
        << " rate_hz=" << rate_hz_ << " horizon=" << settings_.horizon_steps
        << " x " << settings_.prediction_dt_s << "s"
        << " trajectory=" << trajectory_topic_ << " state=" << state_topic_
        << " lateral_velocity=" << (use_cg_twist_ ? "cg_twist" : "pose_displacement")
        << " steering=" << steer_pub_.getTopic());
  }

private:
  template<typename T>
  void param(const char * key, T & value)
  {
    private_nh_.param(key, value, value);
  }

  void readPacejkaAxle(const std::string & prefix, PacejkaParameters & axle)
  {
    private_nh_.param(prefix + "/b_per_rad", axle.b_per_rad, axle.b_per_rad);
    private_nh_.param(prefix + "/c", axle.c, axle.c);
    private_nh_.param(prefix + "/d_n", axle.d_n, axle.d_n);
    private_nh_.param(prefix + "/e", axle.e, axle.e);
    private_nh_.param(prefix + "/min_slip_rad", axle.min_slip_rad, axle.min_slip_rad);
    private_nh_.param(prefix + "/max_slip_rad", axle.max_slip_rad, axle.max_slip_rad);
  }

  void readParameters()
  {
    param("shadow", shadow_);
    param("topics/trajectory", trajectory_topic_);
    param("topics/kinematic_state", state_topic_);
    param("topics/state_child_frame", state_child_frame_);
    param("topics/steering_cmd", steering_topic_);
    param("topics/controller_valid", valid_topic_);
    param("topics/failure_reason", failure_topic_);
    param("topics/target_point", target_topic_);

    param("control_rate_hz", rate_hz_);
    param("solver_budget_ms", solver_budget_ms_);
    param("publish_reserve_ms", publish_reserve_ms_);
    param("kinematic_velocity_scale_to_mps", velocity_scale_);
    param("safety/trajectory_timeout_s", trajectory_timeout_s_);
    param("safety/state_timeout_s", state_timeout_s_);
    param("safety/trajectory_source_timeout_s", trajectory_source_timeout_s_);
    param("safety/state_source_timeout_s", state_source_timeout_s_);
    param("safety/future_stamp_tolerance_s", future_stamp_tolerance_s_);
    param("safety/min_points", min_points_);
    param("safety/pose_jump/distance_m", pose_jump_distance_m_);
    param("safety/pose_jump/motion_tolerance_m", pose_jump_motion_tolerance_m_);
    param("safety/pose_jump/max_acceleration_mps2", pose_jump_max_acceleration_mps2_);
    param("safety/pose_jump/brake_duration_s", pose_jump_hold_s_);

    param("vy_estimator/use_cg_twist", use_cg_twist_);
    param("vy_estimator/use_native_cg_hold", use_native_cg_hold_);
    param("vy_estimator/time_constant_s", vy_filter_tau_s_);
    param("vy_estimator/yaw_rate_filter_tau_s", yaw_rate_filter_tau_s_);
    param("vy_estimator/max_interval_s", vy_max_interval_s_);
    param("vy_estimator/max_abs_mps", vy_max_abs_mps_);
    param("vy_estimator/min_consistent_samples", vy_min_consistent_samples_);

    param("mpc/model", settings_.model);
    param("mpc/horizon_steps", settings_.horizon_steps);
    param("mpc/prediction_dt_s", settings_.prediction_dt_s);
    param("mpc/fine_steering_steps", settings_.fine_steering_steps);
    param("mpc/tail_block_steps", settings_.tail_block_steps);
    param("mpc/dynamic_min_speed_mps", settings_.dynamic_min_speed_mps);
    param("mpc/mixed_speed_preview", settings_.mixed_speed_preview);
    if (settings_.model == "dynamic_lut") {
      param("tire_lut/min_speed_mps", settings_.tire_lut_min_speed_mps);
      param("tire_lut/max_speed_mps", settings_.tire_lut_max_speed_mps);
      param("tire_lut/front/slip_rad", settings_.front_tire_lut.slip_rad);
      param("tire_lut/front/force_n", settings_.front_tire_lut.force_n);
      param("tire_lut/rear/slip_rad", settings_.rear_tire_lut.slip_rad);
      param("tire_lut/rear/force_n", settings_.rear_tire_lut.force_n);
    } else if (settings_.model == "dynamic_pacejka") {
      param("pacejka/min_speed_mps", settings_.pacejka_min_speed_mps);
      param("pacejka/max_speed_mps", settings_.pacejka_max_speed_mps);
      param("pacejka/recover_warm_start", settings_.pacejka_recover_warm_start);
      param("pacejka/linear_support_fallback", settings_.pacejka_linear_support_fallback);
      param("pacejka/weight_steer", settings_.pacejka_weight_steer);
      param("pacejka/max_yaw_bias_radps2", settings_.pacejka_max_yaw_bias_radps2);
      param("pacejka/body_yaw_moment_offset_m", settings_.pacejka_body_yaw_moment_offset_m);
      param("pacejka/morai_gyro_topic", morai_gyro_topic_);
      param("pacejka/use_morai_wheel_feedback", use_morai_wheel_feedback_);
      param("pacejka/morai_ego_topic", morai_ego_topic_);
      readPacejkaAxle("pacejka/front", settings_.front_pacejka);
      readPacejkaAxle("pacejka/rear", settings_.rear_pacejka);
    }
    param("mpc/weight_lateral", settings_.weight_lateral);
    param("mpc/weight_heading", settings_.weight_heading);
    param("mpc/weight_front_lateral", settings_.weight_front_lateral);
    param("mpc/weight_steer", settings_.weight_steer);
    param("mpc/weight_steer_rate", settings_.weight_steer_rate);
    param("mpc/steer_rate_weight_schedule/speed_mps", settings_.steer_rate_weight_speed_mps);
    param("mpc/steer_rate_weight_schedule/weights", settings_.steer_rate_weight_values);
    param("mpc/weight_terminal", settings_.weight_terminal);
    param("mpc/solver_eps_abs", settings_.solver_eps_abs);
    param("mpc/solver_eps_rel", settings_.solver_eps_rel);
    param("mpc/solver_max_iter", settings_.solver_max_iter);

    param("vehicle/wheelbase_m", settings_.wheelbase_m);
    param("vehicle/kinematic_forward_curvature_gain", settings_.kinematic_forward_curvature_gain);
    param("vehicle/front_overhang_m", settings_.front_overhang_m);
    if (!private_nh_.getParam("vehicle/max_steer_rad", settings_.max_steer_rad)) {
      double max_steer_deg = settings_.max_steer_rad * 180.0 / kPi;
      param("vehicle/max_wheel_angle_deg", max_steer_deg);
      settings_.max_steer_rad = max_steer_deg * kPi / 180.0;
    }
    param("vehicle/max_steer_rate_radps", settings_.max_steer_rate_radps);
    param("vehicle/steer_tau_s", settings_.steer_tau_s);
    param("vehicle/steer_delay_s", settings_.steer_delay_s);
    param("vehicle/mass_kg", settings_.mass_kg);
    param("vehicle/lf_m", settings_.lf_m);
    param("vehicle/lr_m", settings_.lr_m);
    param("vehicle/iz_kgm2", settings_.iz_kgm2);
    param("vehicle/cf_nprad", settings_.cf_nprad);
    param("vehicle/cr_nprad", settings_.cr_nprad);
    param("vehicle/body_yaw_moment_offset_m", settings_.linear_body_yaw_moment_offset_m);

    state_child_frame_ = normalizedFrame(state_child_frame_);
    if (
      !positive(rate_hz_) || !positive(solver_budget_ms_) || !positive(publish_reserve_ms_) ||
      solver_budget_ms_ + publish_reserve_ms_ >= kMilliseconds / rate_hz_ ||
      !positive(velocity_scale_) || !positive(trajectory_timeout_s_) ||
      !positive(state_timeout_s_) || !positive(trajectory_source_timeout_s_) ||
      !positive(state_source_timeout_s_) || !std::isfinite(future_stamp_tolerance_s_) ||
      future_stamp_tolerance_s_ < 0.0 || min_points_ < 3 || state_child_frame_.empty() ||
      !positive(pose_jump_distance_m_) || !positive(pose_jump_hold_s_) ||
      !positive(pose_jump_motion_tolerance_m_) || !positive(pose_jump_max_acceleration_mps2_) ||
      !positive(vy_filter_tau_s_) || !positive(vy_max_interval_s_) ||
      vy_max_interval_s_ < kVyMinBaselineS ||
      !std::isfinite(yaw_rate_filter_tau_s_) || yaw_rate_filter_tau_s_ < 0.0 ||
      !positive(vy_max_abs_mps_) || vy_min_consistent_samples_ < 2 ||
      (settings_.pacejka_max_yaw_bias_radps2 > 0.0 && (morai_gyro_topic_.empty() || !use_cg_twist_)) ||
      (use_morai_wheel_feedback_ && morai_ego_topic_.empty()) ||
      (use_native_cg_hold_ && (settings_.model != "dynamic_pacejka" || !use_cg_twist_ ||
        morai_gyro_topic_.empty() || morai_ego_topic_.empty())))
    {
      throw std::invalid_argument("invalid MPC ROS timing, freshness, or state-estimation parameters");
    }
    settings_.control_dt_s = 1.0 / rate_hz_;
  }

  void observeRosTime(const ros::Time & now)
  {
    if (!last_ros_time_.isZero() && now < last_ros_time_) {
      // Both inputs must be reacquired when simulation returns to an earlier stamp.
      trajectory_.clear();
      trajectory_received_ = ros::SteadyTime{};
      state_received_ = ros::SteadyTime{};
      trajectory_stamp_ = ros::Time{};
      trajectory_not_before_ = ros::Time{};
      state_stamp_ = ros::Time{};
      relocation_hold_until_ = ros::SteadyTime{};
      gyro_history_size_ = 0;
      gyro_history_next_ = 0;
      wheel_history_size_ = 0;
      wheel_history_next_ = 0;
      native_cg_history_ = {};
      native_cg_history_next_ = 0;
      resetVy();
      resetController();
    }
    last_ros_time_ = now;
  }

  void trajectoryCallback(const autoware_planning_msgs::Trajectory::ConstPtr & message)
  {
    const ros::SteadyTime received = ros::SteadyTime::now();
    const ros::Time now = ros::Time::now();
    observeRosTime(now);
    const std::string frame = normalizedFrame(message->header.frame_id);
    if (
      !freshSource(now, message->header.stamp, trajectory_source_timeout_s_, future_stamp_tolerance_s_) ||
      message->header.stamp < trajectory_stamp_ || message->header.stamp < trajectory_not_before_)
    {
      return;
    }

    if (frame.empty() || message->points.size() < static_cast<std::size_t>(min_points_)) {
      trajectory_.clear();
      return;
    }
    // Reuse storage as planners refresh the trajectory at a lower rate than the control timer.
    trajectory_.clear();
    trajectory_.reserve(message->points.size());
    for (const auto & point : message->points) {
      double yaw = 0.0;
      if (!validPose(point.pose, yaw) || !std::isfinite(point.longitudinal_velocity_mps)) {
        trajectory_.clear();
        return;
      }
      trajectory_.push_back(
        {point.pose.position.x, point.pose.position.y, yaw, point.longitudinal_velocity_mps});
    }

    if (!trajectory_frame_.empty() && frame != trajectory_frame_) {
      resetController();
    }
    trajectory_frame_ = frame;
    trajectory_stamp_ = message->header.stamp;
    trajectory_received_ = received;
  }

  void resetVyFilter()
  {
    vy_consistent_samples_ = 0;
    filtered_vy_ = 0.0;
  }

  void resetVy()
  {
    resetVyFilter();
    vy_history_size_ = 0;
    vy_history_next_ = 0;
    native_filter_stamp_ = ros::Time{};
    native_filter_yaw_ = 0.0;
    native_pair_stamp_ = ros::Time{};
    native_held_ = false;
  }

  bool isPoseJump(const VehicleState & next, double dt) const
  {
    const double travel_m = std::hypot(next.x - state_.x, next.y - state_.y);
    const double speed_mps = std::max(std::abs(state_.vx), std::abs(next.vx));
    const double expected_distance_m = pose_jump_motion_tolerance_m_ +
      speed_mps * dt + 0.5 * pose_jump_max_acceleration_mps2_ * dt * dt;
    return travel_m >= pose_jump_distance_m_ && travel_m > expected_distance_m;
  }

  bool estimateVy(
    const VehicleState & next, const VehicleState & previous, double baseline_s, double update_s)
  {
    // Project the causal displacement onto the rear-axle body frame at the interval midpoint.
    // Reject inconsistent odometry and localization corrections before using dynamic MPC.
    const double heading_change = std::remainder(next.yaw - previous.yaw, 2.0 * kPi);
    const double mid_yaw = previous.yaw + 0.5 * heading_change;
    const double dx = next.x - previous.x;
    const double dy = next.y - previous.y;
    const double vx = (std::cos(mid_yaw) * dx + std::sin(mid_yaw) * dy) / baseline_s;
    const double vy = (-std::sin(mid_yaw) * dx + std::cos(mid_yaw) * dy) / baseline_s;
    const double mean_vx = 0.5 * (previous.vx + next.vx);
    const double mean_yaw_rate = 0.5 * (previous.yaw_rate + next.yaw_rate);
    if (
      !std::isfinite(vx) || !std::isfinite(vy) || std::abs(vy) > vy_max_abs_mps_ ||
      std::abs(vx - mean_vx) > 1.5 + 0.25 * std::abs(mean_vx) ||
      std::abs(heading_change / baseline_s - mean_yaw_rate) > 0.75 ||
      std::abs(mean_vx) < 0.5)
    {
      return false;
    }
    const double alpha = -std::expm1(-update_s / vy_filter_tau_s_);
    filtered_vy_ = vy_consistent_samples_ == 0 ? vy : filtered_vy_ + alpha * (vy - filtered_vy_);
    if (vy_consistent_samples_ < vy_min_consistent_samples_) {
      ++vy_consistent_samples_;
    }
    return true;
  }

  void updateVy(const VehicleState & next, const ros::Time & stamp, double update_s)
  {
    // Try older causal poses when asynchronous UDP delivery distorts the nearest baseline.
    bool tested_baseline = false;
    for (std::size_t offset = 1; offset <= vy_history_size_; ++offset) {
      const auto index = (vy_history_next_ + kVyHistoryCapacity - offset) % kVyHistoryCapacity;
      const auto & sample = vy_history_[index];
      const double baseline_s = (stamp - sample.stamp).toSec();
      if (baseline_s > vy_max_interval_s_) {
        break;
      }
      if (baseline_s >= kVyMinBaselineS) {
        tested_baseline = true;
        if (estimateVy(next, sample.state, baseline_s, update_s)) {
          return;
        }
      }
    }
    if (tested_baseline) {
      resetVy();
    } else {
      resetVyFilter();
    }
  }

  void gyroCallback(const geometry_msgs::TwistStamped::ConstPtr & message)
  {
    observeRosTime(ros::Time::now());
    if (message->header.stamp.isZero() ||
      normalizedFrame(message->header.frame_id) != state_child_frame_ ||
      !std::isfinite(message->twist.angular.z))
    {
      return;
    }
    // MORAI Competition reports angular velocity in clockwise degrees per second.
    gyro_history_[gyro_history_next_] = {message->header.stamp, -message->twist.angular.z * kPi / 180.0};
    gyro_history_next_ = (gyro_history_next_ + 1) % gyro_history_.size();
    gyro_history_size_ = std::min(gyro_history_size_ + 1, gyro_history_.size());
  }

  void wheelCallback(const morai_msgs::EgoVehicleStatus::ConstPtr & message)
  {
    observeRosTime(ros::Time::now());
    if (use_native_cg_hold_ && !message->header.stamp.isZero() &&
      std::isfinite(message->velocity.y))
    {
      // The receiver converts the MORAI Ego body velocities to m/s before publishing.
      native_cg_history_[native_cg_history_next_] = {message->header.stamp, message->velocity.y};
      native_cg_history_next_ = (native_cg_history_next_ + 1) % native_cg_history_.size();
    }
    const double angle = message->wheel_angle * kPi / 180.0;
    if (message->header.stamp.isZero() || !std::isfinite(angle) ||
      std::abs(angle) > settings_.max_steer_rad)
    {
      return;
    }
    wheel_history_[wheel_history_next_] = {message->header.stamp, angle};
    wheel_history_next_ = (wheel_history_next_ + 1) % wheel_history_.size();
    wheel_history_size_ = std::min(wheel_history_size_ + 1, wheel_history_.size());
  }

  std::optional<double> pairedWheel(const ros::Time & gyro_stamp, const ros::Time & state_stamp) const
  {
    double best_gap = kGyroWheelMaxSeparationS;
    std::optional<double> angle;
    for (std::size_t i = 0; i < wheel_history_size_; ++i) {
      const auto index = (wheel_history_next_ + wheel_history_.size() - 1 - i) % wheel_history_.size();
      const auto & sample = wheel_history_[index];
      const double separation = std::abs((sample.stamp - gyro_stamp).toSec());
      if (sample.stamp <= state_stamp && separation < best_gap) {
        best_gap = separation;
        angle = sample.angle;
      }
    }
    return angle;
  }

  void associateGyro(const ros::Time & state_stamp, VehicleState & state) const
  {
    const GyroSample * latest = nullptr;
    for (std::size_t i = 0; i < gyro_history_size_; ++i) {
      const auto index = (gyro_history_next_ + gyro_history_.size() - 1 - i) % gyro_history_.size();
      const auto & sample = gyro_history_[index];
      const double age = (state_stamp - sample.stamp).toSec();
      if (age >= 0.0 && age <= kGyroToOdometryMaxAgeS && (!latest || sample.stamp > latest->stamp)) {
        latest = &sample;
      }
    }
    if (latest) {
      if (use_morai_wheel_feedback_) {
        state.motion_sample_steering_rad = pairedWheel(latest->stamp, state_stamp);
        if (!state.motion_sample_steering_rad) {
          return;
        }
      }
      state.motion_sample_time_s = latest->stamp.toSec();
      state.motion_sample_yaw_rate = latest->yaw_rate;
    }
  }

  void applyNativeCg(const ros::Time & state_stamp, VehicleState & state)
  {
    native_pair_stamp_ = ros::Time{};
    native_held_ = false;
    state.vy = 0.0;
    state.yaw_rate = 0.0;
    state.vy_valid = false;

    const CgSample * ego = nullptr;
    for (const auto & sample : native_cg_history_) {
      if (!sample.stamp.isZero() && sample.stamp <= state_stamp &&
        (!ego || sample.stamp > ego->stamp))
      {
        ego = &sample;
      }
    }
    if (!ego || std::abs(ego->lateral_mps) > vy_max_abs_mps_) {
      return;
    }
    const GyroSample * gyro = nullptr;
    for (std::size_t i = 0; i < gyro_history_size_; ++i) {
      const auto index = (gyro_history_next_ + gyro_history_.size() - 1 - i) % gyro_history_.size();
      const auto & sample = gyro_history_[index];
      const double separation = (ego->stamp - sample.stamp).toSec();
      if (separation >= 0.0 && separation <= kGyroToOdometryMaxAgeS &&
        (!gyro || sample.stamp > gyro->stamp))
      {
        gyro = &sample;
      }
    }
    if (!gyro) {
      return;
    }
    const double age = (state_stamp - gyro->stamp).toSec();
    if (age > kNativeHoldAtOdometryS) {
      return;
    }
    const bool held = age > kGyroToOdometryMaxAgeS;
    if (held && native_filter_stamp_.isZero()) {
      return;
    }

    const double dt = native_filter_stamp_.isZero() ? 0.0 : (state_stamp - native_filter_stamp_).toSec();
    filtered_yaw_rate_ = gyro->yaw_rate;
    if (yaw_rate_filter_tau_s_ > 0.0 && dt >= kVyMinUpdateIntervalS && dt <= vy_max_interval_s_) {
      const double alpha = -std::expm1(-dt / yaw_rate_filter_tau_s_);
      filtered_yaw_rate_ = native_filter_yaw_ + alpha * (gyro->yaw_rate - native_filter_yaw_);
    }
    if (!held) {
      native_filter_yaw_ = filtered_yaw_rate_;
      native_filter_stamp_ = state_stamp;
    }

    native_pair_stamp_ = gyro->stamp;
    native_held_ = held;
    state.yaw_rate = gyro->yaw_rate;
    // tick() applies the same filtered yaw to the shift and to vehicle prediction.
    state.vy = ego->lateral_mps - settings_.lr_m * state.yaw_rate;
    state.vy_valid = true;
  }

  bool nativeMotionFreshAtCommand(const ros::Time & now) const
  {
    return freshSource(now, native_pair_stamp_, kNativeMaxAtCommandS, future_stamp_tolerance_s_);
  }

  void stateCallback(const nav_msgs::Odometry::ConstPtr & message)
  {
    const ros::SteadyTime received = ros::SteadyTime::now();
    const ros::Time now = ros::Time::now();
    observeRosTime(now);
    if (
      !freshSource(now, message->header.stamp, state_source_timeout_s_, future_stamp_tolerance_s_) ||
      message->header.stamp <= state_stamp_)
    {
      return;
    }

    VehicleState next;
    const std::string frame = normalizedFrame(message->header.frame_id);
    next.x = message->pose.pose.position.x;
    next.y = message->pose.pose.position.y;
    next.vx = message->twist.twist.linear.x * velocity_scale_;
    next.yaw_rate = use_native_cg_hold_ ? 0.0 : message->twist.twist.angular.z;
    next.vy_valid = false;
    if (
      frame.empty() || normalizedFrame(message->child_frame_id) != state_child_frame_ ||
      !validPose(message->pose.pose, next.yaw) || !std::isfinite(next.vx) ||
      !std::isfinite(next.yaw_rate))
    {
      state_received_ = ros::SteadyTime{};
      resetVy();
      return;
    }

    double yaw_rate_update_s = 0.0;
    if (!state_received_.isZero() && frame == state_frame_) {
      const double dt = (message->header.stamp - state_stamp_).toSec();
      if (isPoseJump(next, dt)) {
        resetVy();
        resetController();
        relocation_hold_until_ = received + ros::WallDuration(pose_jump_hold_s_);
        // A trajectory retained by the planner before the jump must not guide recovery.
        trajectory_.clear();
        trajectory_received_ = ros::SteadyTime{};
        trajectory_not_before_ = message->header.stamp;
      } else if (
        settings_.model != "kinematic" && dt < kVyMinUpdateIntervalS &&
        (received - state_received_).toSec() <= vy_max_interval_s_)
      {
        // Keep the last accepted sample and its freshness on a closely spaced UDP burst.
        return;
      } else if (
        settings_.model != "kinematic" && dt >= kVyMinUpdateIntervalS && dt <= vy_max_interval_s_)
      {
        if (!use_cg_twist_) {
          updateVy(next, message->header.stamp, dt);
        }
        if ((received - state_received_).toSec() <= vy_max_interval_s_) {
          yaw_rate_update_s = dt;
        }
      } else {
        resetVy();
      }
    } else {
      resetVy();
      resetController();
    }

    next.vy = filtered_vy_;
    next.vy_valid = vy_consistent_samples_ >= vy_min_consistent_samples_;
    if (use_native_cg_hold_) {
      applyNativeCg(message->header.stamp, next);
    } else if (settings_.model != "kinematic") {
      if (use_cg_twist_) {
        const double cg_vy = message->twist.twist.linear.y * velocity_scale_;
        next.vy_valid = std::isfinite(cg_vy) && std::abs(cg_vy) <= vy_max_abs_mps_;
        // VehicleState represents rear-axle motion; native MORAI twist is at the CG.
        next.vy = next.vy_valid ? cg_vy - settings_.lr_m * next.yaw_rate : 0.0;
      }
      if (yaw_rate_filter_tau_s_ > 0.0 && yaw_rate_update_s > 0.0) {
        const double alpha = -std::expm1(-yaw_rate_update_s / yaw_rate_filter_tau_s_);
        filtered_yaw_rate_ += alpha * (next.yaw_rate - filtered_yaw_rate_);
      } else {
        filtered_yaw_rate_ = next.yaw_rate;
      }
      if (!use_cg_twist_) {
        vy_history_[vy_history_next_] = {message->header.stamp, next};
        vy_history_next_ = (vy_history_next_ + 1) % kVyHistoryCapacity;
        vy_history_size_ = std::min(vy_history_size_ + 1, kVyHistoryCapacity);
      }
    }
    if (settings_.pacejka_max_yaw_bias_radps2 > 0.0) {
      associateGyro(message->header.stamp, next);
    }
    state_ = next;
    state_frame_ = frame;
    state_received_ = received;
    state_stamp_ = message->header.stamp;
  }

  void resetController()
  {
    if (controller_has_history_) {
      controller_->reset();
      controller_has_history_ = false;
    }
    last_step_start_ = ros::SteadyTime{};
  }

  void publishCommand(const Result & result)
  {
    std_msgs::Float64 steering;
    steering.data = result.valid ? result.steering_rad : 0.0;
    std_msgs::Bool validity;
    validity.data = result.valid;
    std_msgs::String failure;
    failure.data = result.failure_reason;

    // Deassert validity before the stop command. Assert only after sending the new steering.
    if (!result.valid) {
      valid_pub_.publish(validity);
    }
    steer_pub_.publish(steering);
    if (result.valid) {
      valid_pub_.publish(validity);
    }
    failure_pub_.publish(failure);
  }

  void publishDiagnostics(
    const Result & result, const ros::Time & now, double release_lateness_ms,
    double compute_ms, double release_to_command_ms, bool deadline_miss,
    double state_age_ms, double trajectory_age_ms)
  {
    if (result.valid) {
      geometry_msgs::PoseStamped target;
      target.header.frame_id = trajectory_frame_;
      target.header.stamp = now;
      target.pose.position.x = result.target_x;
      target.pose.position.y = result.target_y;
      target.pose.orientation.z = std::sin(0.5 * result.target_yaw);
      target.pose.orientation.w = std::cos(0.5 * result.target_yaw);
      target_pub_.publish(target);
    }

    // Replay tooling consumes these stable positions. New timing fields are appended.
    timing_message_.data = {
      release_lateness_ms, compute_ms, release_to_command_ms, result.solver_ms,
      static_cast<double>(result.iterations), result.valid ? 1.0 : 0.0,
      deadline_miss ? 1.0 : 0.0, state_age_ms, trajectory_age_ms, result.update_ms,
      result.total_ms, static_cast<double>(result.control_variables), result.qp_step_fraction,
      static_cast<double>(result.pacejka_anchor_retry)};
    if (settings_.pacejka_max_yaw_bias_radps2 > 0.0) {
      timing_message_.data.push_back(result.pacejka_yaw_bias_radps2);
      timing_message_.data.push_back(state_.motion_sample_time_s);
      timing_message_.data.push_back(state_.motion_sample_time_s > 0.0 ?
        kMilliseconds * (now.toSec() - state_.motion_sample_time_s) : -1.0);
      if (use_morai_wheel_feedback_) {
        timing_message_.data.push_back(state_.motion_sample_steering_rad.value_or(0.0));
        timing_message_.data.push_back(state_.motion_sample_steering_rad ? 1.0 : 0.0);
      }
    }
    timing_pub_.publish(timing_message_);

    std_msgs::String text;
    text.data = result.solver_status;
    status_pub_.publish(text);
    text.data = result.active_model;
    model_pub_.publish(text);

    std_msgs::Float64 sample;
    sample.data = result.lateral_error_m;
    lateral_error_pub_.publish(sample);
    sample.data = result.heading_error_rad;
    heading_error_pub_.publish(sample);
    sample.data = state_.vy;
    estimated_vy_pub_.publish(sample);
    std_msgs::Bool vy_valid;
    vy_valid.data = state_.vy_valid && state_age_ms >= 0.0 && state_age_ms <= kMilliseconds * vy_max_interval_s_ &&
      (!use_native_cg_hold_ || nativeMotionFreshAtCommand(now));
    estimated_vy_valid_pub_.publish(vy_valid);
    if (use_native_cg_hold_) {
      text.data = native_pair_stamp_.isZero() ? "unavailable" :
        !nativeMotionFreshAtCommand(now) ? "expired" : native_held_ ? "causal_hold" : "strict_pair";
      native_status_pub_.publish(text);
      sample.data = native_pair_stamp_.isZero() ? -1.0 : kMilliseconds * (now - native_pair_stamp_).toSec();
      native_age_pub_.publish(sample);
    }
  }

  void tick(const ros::SteadyTimerEvent & event)
  {
    const ros::SteadyTime start = ros::SteadyTime::now();
    const ros::SteadyTime deadline = event.current_expected + ros::WallDuration(settings_.control_dt_s);
    const ros::Time now = ros::Time::now();
    observeRosTime(now);
    const double state_age_s = state_received_.isZero() ? -1.0 : (start - state_received_).toSec();
    const double trajectory_age_s =
      trajectory_received_.isZero() ? -1.0 : (start - trajectory_received_).toSec();

    Result result;
    if (
      state_age_s < 0.0 || state_age_s > state_timeout_s_ ||
      !freshSource(now, state_stamp_, state_source_timeout_s_, future_stamp_tolerance_s_))
    {
      result.failure_reason = "stale or unavailable odometry";
    } else if (start < relocation_hold_until_) {
      result.failure_reason = "holding for localization jump";
    } else if (
      trajectory_.empty() || trajectory_age_s < 0.0 || trajectory_age_s > trajectory_timeout_s_ ||
      !freshSource(now, trajectory_stamp_, trajectory_source_timeout_s_, future_stamp_tolerance_s_))
    {
      result.failure_reason = "stale or unavailable trajectory";
    } else if (trajectory_frame_ != state_frame_) {
      result.failure_reason = "trajectory and odometry frame mismatch";
    } else {
      const double remaining_s =
        (deadline - ros::SteadyTime::now()).toSec() - publish_reserve_ms_ / kMilliseconds;
      const double budget_s = std::min(solver_budget_ms_ / kMilliseconds, remaining_s);
      if (budget_s <= 0.0) {
        result.failure_reason = "control deadline has no remaining solve budget";
      } else {
        double tick_dt_s = last_step_start_.isZero() ? settings_.control_dt_s :
          (start - last_step_start_).toSec();
        if (!positive(tick_dt_s) || tick_dt_s > 2.0 * settings_.control_dt_s) {
          resetController();
          tick_dt_s = settings_.control_dt_s;
        }
        VehicleState state = state_;
        state.vy_valid = state.vy_valid && state_age_s <= vy_max_interval_s_ &&
          (!use_native_cg_hold_ || nativeMotionFreshAtCommand(now));
        if (state.motion_sample_time_s > 0.0) {
          const double observation_age = now.toSec() - state.motion_sample_time_s;
          // rosbag's /clock can trail messages that have already arrived at this node.
          state.motion_sample_age_s = std::max(0.0, observation_age);
          if (observation_age < -future_stamp_tolerance_s_ || observation_age > kYawObservationMaxAgeS) {
            state.motion_sample_time_s = 0.0;
          }
        }
        if (yaw_rate_filter_tau_s_ > 0.0 && state.vy_valid) {
          // The dynamic model uses this same yaw rate for the CG velocity shift and prediction.
          if (use_cg_twist_) {
            state.vy += settings_.lr_m * (state.yaw_rate - filtered_yaw_rate_);
          }
          state.yaw_rate = filtered_yaw_rate_;
        }
        last_step_start_ = start;
        controller_has_history_ = true;
        result = controller_->step(trajectory_, state, tick_dt_s, budget_s);
      }
    }

    if (
      result.valid &&
      (deadline - ros::SteadyTime::now()).toSec() <= publish_reserve_ms_ / kMilliseconds)
    {
      result.valid = false;
      result.failure_reason = "control deadline exceeded after solve";
    }
    if (result.valid && !std::isfinite(result.steering_rad)) {
      result.valid = false;
      result.failure_reason = "non-finite steering";
    }
    publishCommand(result);
    const ros::SteadyTime sent = ros::SteadyTime::now();
    if (!result.valid) {
      resetController();
      ROS_WARN_STREAM_THROTTLE(1.0, "MPC lateral invalid: " << result.failure_reason);
    }

    publishDiagnostics(
      result, now, kMilliseconds * std::max(0.0, (start - event.current_expected).toSec()),
      kMilliseconds * (sent - start).toSec(),
      kMilliseconds * std::max(0.0, (sent - event.current_expected).toSec()),
      sent > deadline, state_age_s < 0.0 ? -1.0 : kMilliseconds * state_age_s,
      trajectory_age_s < 0.0 ? -1.0 : kMilliseconds * trajectory_age_s);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber trajectory_sub_;
  ros::Subscriber state_sub_;
  ros::Subscriber gyro_sub_;
  ros::Subscriber wheel_sub_;
  ros::Publisher steer_pub_;
  ros::Publisher valid_pub_;
  ros::Publisher failure_pub_;
  ros::Publisher target_pub_;
  ros::Publisher timing_pub_;
  std_msgs::Float64MultiArray timing_message_;
  ros::Publisher status_pub_;
  ros::Publisher model_pub_;
  ros::Publisher lateral_error_pub_;
  ros::Publisher heading_error_pub_;
  ros::Publisher estimated_vy_pub_;
  ros::Publisher estimated_vy_valid_pub_;
  ros::Publisher native_status_pub_;
  ros::Publisher native_age_pub_;
  ros::SteadyTimer timer_;

  Settings settings_;
  std::unique_ptr<Controller> controller_;
  bool controller_has_history_{false};
  bool shadow_{true};
  std::string trajectory_topic_{"/planning/trajectory"};
  std::string state_topic_{"/localization/control_kinematic_state"};
  std::string state_child_frame_{"base_link"};
  std::string steering_topic_{"/control/command/steering"};
  std::string valid_topic_{"/control/autoware/controller_valid"};
  std::string failure_topic_{"/control/autoware/failure_reason"};
  std::string target_topic_{"/control/autoware/target_point"};
  std::string morai_gyro_topic_{"/competition/raw_twist"};
  std::string morai_ego_topic_{"/Ego_topic"};
  bool use_morai_wheel_feedback_{false};

  double rate_hz_{50.0};
  double solver_budget_ms_{8.0};
  double publish_reserve_ms_{1.0};
  double velocity_scale_{1.0};
  double trajectory_timeout_s_{0.5};
  double state_timeout_s_{0.5};
  double trajectory_source_timeout_s_{0.5};
  double state_source_timeout_s_{0.5};
  double future_stamp_tolerance_s_{0.1};
  int min_points_{3};
  double pose_jump_distance_m_{7.0};
  double pose_jump_motion_tolerance_m_{1.0};
  double pose_jump_max_acceleration_mps2_{10.0};
  double pose_jump_hold_s_{1.0};
  bool use_cg_twist_{false};
  bool use_native_cg_hold_{false};
  bool native_held_{false};
  ros::Time native_pair_stamp_;
  ros::Time native_filter_stamp_;
  double native_filter_yaw_{0.0};
  struct CgSample
  {
    ros::Time stamp;
    double lateral_mps{0.0};
  };
  std::array<CgSample, 16> native_cg_history_{};
  std::size_t native_cg_history_next_{0};
  double vy_filter_tau_s_{0.1};
  double yaw_rate_filter_tau_s_{0.0};
  double vy_max_interval_s_{0.12};
  double vy_max_abs_mps_{4.0};
  int vy_min_consistent_samples_{3};
  int vy_consistent_samples_{0};
  double filtered_vy_{0.0};
  double filtered_yaw_rate_{0.0};
  struct StampedState
  {
    ros::Time stamp;
    VehicleState state;
  };
  std::array<StampedState, kVyHistoryCapacity> vy_history_{};
  std::size_t vy_history_size_{0};
  std::size_t vy_history_next_{0};
  struct GyroSample
  {
    ros::Time stamp;
    double yaw_rate{0.0};
  };
  std::array<GyroSample, 16> gyro_history_{};
  std::size_t gyro_history_size_{0};
  std::size_t gyro_history_next_{0};
  struct WheelSample
  {
    ros::Time stamp;
    double angle{0.0};
  };
  std::array<WheelSample, 16> wheel_history_{};
  std::size_t wheel_history_size_{0};
  std::size_t wheel_history_next_{0};

  std::vector<ReferencePoint> trajectory_;
  VehicleState state_;
  std::string trajectory_frame_;
  std::string state_frame_;
  ros::Time trajectory_stamp_;
  ros::Time trajectory_not_before_;
  ros::Time state_stamp_;
  ros::Time last_ros_time_;
  ros::SteadyTime trajectory_received_;
  ros::SteadyTime state_received_;
  ros::SteadyTime relocation_hold_until_;
  ros::SteadyTime last_step_start_;
};
}  // namespace mpc_lateral_controller

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "mpc_lateral_controller");
  try {
    mpc_lateral_controller::MpcLateralNode node;
    // One queue serializes the input snapshots and solver state.
    ros::spin();
  } catch (const std::exception & error) {
    ROS_FATAL_STREAM("MPC lateral initialization failed: " << error.what());
    return 1;
  }
  return 0;
}
