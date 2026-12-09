#include "mpc_lateral_controller/core.hpp"

#include <Eigen/Core>
#include <Eigen/LU>
#include <osqp.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>
#include <utility>

namespace mpc_lateral_controller
{
namespace
{

using Clock = std::chrono::steady_clock;
using Position = Eigen::Vector2d;
constexpr int kStateSize = 5;
using ModelMatrix = Eigen::Matrix<double, kStateSize, kStateSize>;
using ModelVector = Eigen::Matrix<double, kStateSize, 1>;

constexpr int kLateralError = 0;
constexpr int kHeadingError = 1;
constexpr int kCgLateralVelocity = 2;
constexpr int kYawRate = 3;
constexpr int kAppliedSteering = 4;

constexpr double kPi = 3.141592653589793;
constexpr double kMinSegment = 1e-4;
constexpr double kProjectionLimitM = 4.0;
constexpr double kMinAlignment = 0.25;
constexpr double kDirectionThresholdMps = 0.15;
constexpr double kDynamicHysteresisMps = 0.5;
constexpr double kSolutionFeasibilityRad = 1e-4;

double elapsedSeconds(const Clock::time_point start)
{
  return std::chrono::duration<double>(Clock::now() - start).count();
}

double wrapAngle(const double angle)
{
  return std::remainder(angle, 2.0 * kPi);
}

double cross(const Position & a, const Position & b)
{
  return a.x() * b.y() - a.y() * b.x();
}

bool positive(const double value)
{
  return std::isfinite(value) && value > 0.0;
}

bool nonnegative(const double value)
{
  return std::isfinite(value) && value >= 0.0;
}

void validateSettings(const Settings & s)
{
  const bool bounded_size = s.horizon_steps >= 2 && s.horizon_steps <= 100 &&
    s.tail_block_steps >= 1 && s.tail_block_steps <= s.horizon_steps &&
    s.fine_steering_steps >= 0 && s.fine_steering_steps <= s.horizon_steps;
  if (!bounded_size || (s.tail_block_steps > 1 && s.fine_steering_steps < 1) ||
    !positive(s.prediction_dt_s) || !positive(s.control_dt_s) ||
    !positive(s.wheelbase_m) || !positive(s.max_steer_rad) ||
    s.max_steer_rad >= kPi / 2.0 || !positive(s.max_steer_rate_radps) ||
    !nonnegative(s.steer_tau_s) || !nonnegative(s.steer_delay_s) ||
    !positive(s.weight_lateral) || !nonnegative(s.weight_heading) ||
    !positive(s.weight_steer) || !nonnegative(s.weight_steer_rate) ||
    !positive(s.weight_terminal) || !positive(s.solver_eps_abs) ||
    !positive(s.solver_eps_rel) || s.solver_max_iter <= 0)
  {
    throw std::invalid_argument("invalid MPC horizon, steering limits, weights or solver settings");
  }

  if (s.model != "kinematic" && s.model != "dynamic") {
    throw std::invalid_argument("MPC model must be kinematic or dynamic");
  }
  if (s.model == "dynamic" &&
    (!positive(s.mass_kg) || !positive(s.lf_m) || !positive(s.lr_m) ||
    !positive(s.iz_kgm2) || !positive(s.cf_nprad) || !positive(s.cr_nprad) ||
    !positive(s.dynamic_min_speed_mps) ||
    std::abs(s.lf_m + s.lr_m - s.wheelbase_m) > 0.02 * s.wheelbase_m))
  {
    throw std::invalid_argument("dynamic MPC requires measured mass, axle geometry, inertia and tire stiffness");
  }
}

struct PathPoint
{
  Position position;
  double station;
  double speed;
};

struct Projection
{
  double station{0.0};
  double tangent{0.0};
  double lateral_error{0.0};
  int direction{1};
};

class ReferencePath
{
public:
  bool assign(const std::vector<ReferencePoint> & points)
  {
    points_.clear();
    points_.reserve(points.size());
    for (const ReferencePoint & point : points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.yaw) || !std::isfinite(point.velocity_mps))
      {
        return false;
      }
      const Position position(point.x, point.y);
      const double length =
        points_.empty() ? 0.0 : (position - points_.back().position).norm();
      if (!std::isfinite(length)) {
        return false;
      }
      if (!points_.empty() && length < kMinSegment) {
        // Use the most restrictive speed at repeated stop points.
        if (std::abs(point.velocity_mps) < std::abs(points_.back().speed)) {
          points_.back().speed = point.velocity_mps;
        }
        continue;
      }
      const double station = points_.empty() ? 0.0 : points_.back().station + length;
      if (!std::isfinite(station)) {
        return false;
      }
      points_.push_back({position, station, point.velocity_mps});
    }
    return points_.size() >= 2;
  }

  bool project(
    const VehicleState & state, const double dt, const bool has_anchor,
    const double previous_station, Projection * result) const
  {
    const Position ego(state.x, state.y);
    const Position body_forward(std::cos(state.yaw), std::sin(state.yaw));
    double best_score = std::numeric_limits<double>::infinity();
    for (std::size_t i = 1; i < points_.size(); ++i) {
      const PathPoint & a = points_[i - 1];
      const PathPoint & b = points_[i];
      const double length = b.station - a.station;
      const Position tangent = (b.position - a.position) / length;
      const double along = std::clamp((ego - a.position).dot(tangent), 0.0, length);
      const double station = a.station + along;
      const Position projected = a.position + tangent * along;
      const double distance_squared = (ego - projected).squaredNorm();
      if (distance_squared > kProjectionLimitM * kProjectionLimitM) {
        continue;
      }

      const double fraction = along / length;
      const double target_speed = a.speed + fraction * (b.speed - a.speed);
      int direction = 1;
      if (std::abs(state.vx) >= kDirectionThresholdMps) {
        direction = state.vx < 0.0 ? -1 : 1;
      } else if (std::abs(target_speed) >= kDirectionThresholdMps) {
        direction = target_speed < 0.0 ? -1 : 1;
      } else if (tangent.dot(body_forward) < 0.0) {
        direction = -1;
      }
      const double alignment = direction * tangent.dot(body_forward);
      if (alignment < kMinAlignment) {
        continue;
      }
      const double station_error = station - (previous_station + std::abs(state.vx) * dt);
      const double score = distance_squared + 2.0 * (1.0 - alignment) +
        (has_anchor ? 0.04 * station_error * station_error : 0.0);
      if (score < best_score) {
        best_score = score;
        *result = {station, std::atan2(tangent.y(), tangent.x()),
          cross(tangent, ego - projected), direction};
      }
    }
    return std::isfinite(best_score);
  }

  const Position & front() const {return points_.front().position;}
  const Position & back() const {return points_.back().position;}
  double length() const {return points_.back().station;}

  Position position(const double station) const
  {
    const auto [index, fraction] = interval(station);
    return points_[index - 1].position +
      fraction * (points_[index].position - points_[index - 1].position);
  }

  double speed(const double station) const
  {
    const auto [index, fraction] = interval(station);
    return points_[index - 1].speed + fraction * (points_[index].speed - points_[index - 1].speed);
  }

  double tangent(const double station, const double fallback) const
  {
    const Position chord = position(station + 0.75) - position(station - 0.75);
    return chord.squaredNorm() > kMinSegment * kMinSegment ?
           std::atan2(chord.y(), chord.x()) : fallback;
  }

  double curvature(const double station) const
  {
    const double half_span = std::min(1.5, length() / 2.0);
    const double center = std::clamp(station, half_span, length() - half_span);
    const Position a = position(center - half_span);
    const Position b = position(center);
    const Position c = position(center + half_span);
    const Position ab = b - a;
    const Position bc = c - b;
    const double lengths = ab.norm() * bc.norm() * (c - a).norm();
    return lengths > 1e-8 ? 2.0 * cross(ab, bc) / lengths : 0.0;
  }

private:
  std::pair<std::size_t, double> interval(const double station) const
  {
    const double clamped = std::clamp(station, 0.0, length());
    const auto upper = std::upper_bound(
      points_.begin() + 1, points_.end(), clamped,
      [](const double query, const PathPoint & point) {return query < point.station;});
    const std::size_t index = std::min(
      static_cast<std::size_t>(upper - points_.begin()), points_.size() - 1);
    const double from = points_[index - 1].station;
    return {index, (clamped - from) / (points_[index].station - from)};
  }

  std::vector<PathPoint> points_;
};

struct Preview
{
  double speed;
  double curvature;
};

struct Command
{
  double time;
  double angle;
};

struct Model
{
  ModelMatrix a{ModelMatrix::Zero()};
  ModelVector b{ModelVector::Zero()};
  ModelVector bias{ModelVector::Zero()};
  double feedforward{0.0};
};

Model makeModel(
  const Settings & s, const Preview & preview, const int direction, const bool dynamic)
{
  const double speed = preview.speed;
  const double curvature = preview.curvature;
  Model model;
  model.a(kLateralError, kHeadingError) = speed;

  // First-order expansion of the path-frame denominator 1 - curvature * lateral_error.
  model.a(kHeadingError, kLateralError) = -speed * curvature * curvature;
  model.bias(kHeadingError) = -speed * curvature;

  if (dynamic) {
    const double front = s.cf_nprad;
    const double rear = s.cr_nprad;
    const double moment = s.lr_m * rear - s.lf_m * front;
    model.a(kLateralError, kCgLateralVelocity) = 1.0;
    model.a(kLateralError, kYawRate) = -s.lr_m;
    model.a(kHeadingError, kYawRate) = 1.0;
    model.a(kCgLateralVelocity, kCgLateralVelocity) = -(front + rear) / (s.mass_kg * speed);
    model.a(kCgLateralVelocity, kYawRate) = moment / (s.mass_kg * speed) - speed;
    model.a(kYawRate, kCgLateralVelocity) = moment / (s.iz_kgm2 * speed);
    model.a(kYawRate, kYawRate) =
      -(s.lf_m * s.lf_m * front + s.lr_m * s.lr_m * rear) / (s.iz_kgm2 * speed);
    model.b(kCgLateralVelocity) = front / s.mass_kg;
    model.b(kYawRate) = s.lf_m * front / s.iz_kgm2;
    model.feedforward = curvature * (
      s.wheelbase_m + s.mass_kg * speed * speed / s.wheelbase_m *
      (s.lr_m / front - s.lf_m / rear));
  } else {
    const double v_over_l = direction * speed / s.wheelbase_m;
    const double nominal_steering = std::clamp(
      std::atan(direction * s.wheelbase_m * curvature), -s.max_steer_rad, s.max_steer_rad);
    const double tangent = std::tan(nominal_steering);
    const double slope = v_over_l * (1.0 + tangent * tangent);
    model.b(kHeadingError) = slope;
    model.bias(kHeadingError) += v_over_l * tangent - slope * nominal_steering;
    model.feedforward = nominal_steering;
  }
  model.feedforward = std::clamp(model.feedforward, -s.max_steer_rad, s.max_steer_rad);

  return model;
}

class QpWorkspace
{
public:
  QpWorkspace(const Settings & s, const int dimensions)
  : count_(dimensions),
    p_offsets_(count_ + 1), p_rows_(count_ * (count_ + 1) / 2),
    p_initial_(p_rows_.size(), 0.0), p_values_(p_rows_.size(), 0.0),
    a_offsets_(count_ + 1), a_rows_(3 * count_ - 1), a_values_(a_rows_.size()),
    linear_(count_, 0.0), lower_(2 * count_), upper_(2 * count_),
    warm_primal_(count_, 0.0), warm_dual_(2 * count_, 0.0)
  {
    c_int p_index = 0;
    c_int a_index = 0;
    for (int col = 0; col < count_; ++col) {
      p_offsets_[col] = p_index;
      for (int row = 0; row <= col; ++row) {
        p_rows_[p_index] = row;
        p_initial_[p_index] = row == col ? 1.0 : 0.0;
        ++p_index;
      }

      // I bounds absolute steering, D bounds the change to each preceding move.
      a_offsets_[col] = a_index;
      a_rows_[a_index] = col;
      a_values_[a_index++] = 1.0;
      a_rows_[a_index] = count_ + col;
      a_values_[a_index++] = 1.0;
      if (col + 1 < count_) {
        a_rows_[a_index] = count_ + col + 1;
        a_values_[a_index++] = -1.0;
      }
      lower_[col] = -s.max_steer_rad;
      upper_[col] = s.max_steer_rad;
      lower_[count_ + col] = -s.max_steer_rate_radps * s.prediction_dt_s;
      upper_[count_ + col] = s.max_steer_rate_radps * s.prediction_dt_s;
    }
    p_offsets_[count_] = p_index;
    a_offsets_[count_] = a_index;
    p_values_ = p_initial_;

    csc p{p_index, count_, count_, p_offsets_.data(), p_rows_.data(), p_initial_.data(), -1};
    csc a{a_index, 2 * count_, count_, a_offsets_.data(), a_rows_.data(), a_values_.data(), -1};
    OSQPData data{count_, 2 * count_, &p, &a, linear_.data(), lower_.data(), upper_.data()};
    OSQPSettings options;
    osqp_set_default_settings(&options);
    options.verbose = false;
    options.polish = false;
    options.warm_start = true;
    options.eps_abs = s.solver_eps_abs;
    options.eps_rel = s.solver_eps_rel;
    options.max_iter = s.solver_max_iter;
    options.check_termination = 5;
    const auto status = osqp_setup(&workspace_, &data, &options);
    if (status != 0 || workspace_ == nullptr) {
      if (workspace_) {
        osqp_cleanup(workspace_);
      }
      throw std::runtime_error("OSQP could not initialize the MPC workspace");
    }
  }

  ~QpWorkspace()
  {
    osqp_cleanup(workspace_);
  }

  const c_float * solve(
    const Eigen::MatrixXd & hessian, const Eigen::VectorXd & linear,
    const Eigen::VectorXd & warm, const double last_command,
    const double first_change, const double next_change, const double time_limit_s,
    Result * result)
  {
    const auto update_start = Clock::now();
    bool hessian_changed = false;
    c_int index = 0;
    for (int col = 0; col < count_; ++col) {
      for (int row = 0; row <= col; ++row) {
        const c_float value = hessian(row, col);
        hessian_changed |= value != p_values_[index];
        p_values_[index++] = value;
      }
      linear_[col] = linear[col];
      warm_primal_[col] = warm[col];
    }
    lower_[count_] = last_command - first_change;
    upper_[count_] = last_command + first_change;
    const auto matrix_status = hessian_changed ?
      osqp_update_P(workspace_, p_values_.data(), nullptr, index) : 0;
    if (matrix_status != 0) {
      std::fill(p_values_.begin(), p_values_.end(), std::numeric_limits<c_float>::infinity());
    }
    const bool updated = matrix_status == 0 &&
      osqp_update_lin_cost(workspace_, linear_.data()) == 0 &&
      osqp_update_bounds(workspace_, lower_.data(), upper_.data()) == 0 &&
      osqp_warm_start(workspace_, warm_primal_.data(), warm_dual_.data()) == 0;
    result->update_ms = 1000.0 * elapsedSeconds(update_start);
    if (!updated) {
      result->failure_reason = "osqp_update_failed";
      return nullptr;
    }

    if (elapsedSeconds(update_start) >= time_limit_s) {
      result->failure_reason = "solver_deadline";
      return nullptr;
    }
#if defined(PROFILING)
    // OSQP assigns data-update time to the next solve's elapsed budget.
    if (osqp_update_time_limit(workspace_, time_limit_s) != 0) {
      result->failure_reason = "osqp_time_limit_failed";
      return nullptr;
    }
#endif
    const auto solve_start = Clock::now();
    const auto solve_status = osqp_solve(workspace_);
    result->solver_ms = 1000.0 * elapsedSeconds(solve_start);
    result->iterations = static_cast<int>(workspace_->info->iter);
    result->solver_status = workspace_->info->status;
    if (elapsedSeconds(update_start) > time_limit_s) {
      result->failure_reason = "solver_deadline";
      return nullptr;
    }
    if (solve_status != 0 || workspace_->info->status_val != OSQP_SOLVED) {
      result->failure_reason = "osqp_" + result->solver_status;
      return nullptr;
    }

    const c_float * solution = workspace_->solution->x;
    for (int i = 0; i < count_; ++i) {
      const double previous = i == 0 ? last_command : solution[i - 1];
      const double change = i == 0 ? first_change : next_change;
      if (!std::isfinite(solution[i]) ||
        solution[i] < lower_[i] - kSolutionFeasibilityRad ||
        solution[i] > upper_[i] + kSolutionFeasibilityRad ||
        std::abs(solution[i] - previous) > change + kSolutionFeasibilityRad)
      {
        result->failure_reason = "osqp_steering_constraint_violation";
        return nullptr;
      }
    }
    return solution;
  }

private:
  int count_;
  std::vector<c_int> p_offsets_, p_rows_;
  std::vector<c_float> p_initial_, p_values_;
  std::vector<c_int> a_offsets_, a_rows_;
  std::vector<c_float> a_values_, linear_, lower_, upper_, warm_primal_, warm_dual_;
  OSQPWorkspace * workspace_{nullptr};
};

int independentMoves(const Settings & settings)
{
  const int fine = settings.fine_steering_steps;
  const int tail = settings.horizon_steps - fine;
  return fine + (tail + settings.tail_block_steps - 1) / settings.tail_block_steps;
}

}  // namespace

class Controller::Impl
{
public:
  explicit Impl(const Settings & settings)
  : s_(settings),
    first_steps_(s_.horizon_steps, 0), preview_(s_.horizon_steps),
    moves_(independentMoves(s_)), qp_(s_, moves_),
    sensitivity_(kStateSize, moves_), sensitivity_next_(kStateSize, moves_),
    hessian_(moves_, moves_), linear_(moves_), delayed_weights_(moves_),
    warm_(moves_), prior_(s_.horizon_steps)
  {
    for (int step = 0; step < s_.horizon_steps; ++step) {
      if (step >= s_.fine_steering_steps) {
        first_steps_[step] = s_.fine_steering_steps +
          (step - s_.fine_steering_steps) / s_.tail_block_steps;
      } else {
        first_steps_[step] = step;
      }
    }
    reset();
  }

  void reset()
  {
    commands_.clear();
    time_ = 0.0;
    applied_ = 0.0;
    previous_command_ = 0.0;
    prior_.setZero();
    has_projection_ = false;
    dynamic_active_ = false;
  }

  Result step(
    const std::vector<ReferencePoint> & reference, const VehicleState & state,
    const double tick_dt, const double budget)
  {
    const auto start = Clock::now();
    Result result;
    result.active_model = "kinematic";
    result.control_variables = moves_;
    const auto end = [&]() {
      result.total_ms = 1000.0 * elapsedSeconds(start);
      return result;
    };

    if (!positive(tick_dt) || !positive(budget) ||
      !std::isfinite(state.x) || !std::isfinite(state.y) || !std::isfinite(state.yaw) ||
      !std::isfinite(state.vx) || !std::isfinite(state.yaw_rate) ||
      (state.vy_valid && !std::isfinite(state.vy)))
    {
      result.failure_reason = "invalid_state_or_timing";
      return end();
    }
    if (!path_.assign(reference)) {
      result.failure_reason = "trajectory_has_no_valid_segment";
      return end();
    }

    updateActuator(tick_dt);
    const bool same_path = has_projection_ &&
      (path_.front() - previous_front_).squaredNorm() < 0.01 &&
      (path_.back() - previous_back_).squaredNorm() < 0.01 &&
      std::abs(path_.length() - previous_length_) < 0.1;
    Projection projection;
    if (!path_.project(state, tick_dt, same_path, previous_station_, &projection)) {
      result.failure_reason = "no_nearby_heading_aligned_reference";
      return end();
    }
    const double target_speed = path_.speed(projection.station);
    if (target_speed * projection.direction < -kDirectionThresholdMps &&
      std::abs(state.vx) >= kDirectionThresholdMps)
    {
      result.failure_reason = "trajectory_motion_direction_mismatch";
      return end();
    }
    const double tangent = path_.tangent(projection.station, projection.tangent);
    const double reverse_turn = projection.direction < 0 ? kPi : 0.0;
    result.heading_error_rad = wrapAngle(state.yaw - tangent - reverse_turn);
    if (std::abs(result.heading_error_rad) >= std::acos(kMinAlignment)) {
      result.failure_reason = "invalid_reference_tangent";
      return end();
    }
    result.lateral_error_m = projection.lateral_error;

    preparePreview(projection, state.vx);
    const double threshold = s_.dynamic_min_speed_mps +
      (dynamic_active_ ? 0.0 : kDynamicHysteresisMps);
    const bool dynamic = s_.model == "dynamic" && projection.direction > 0 &&
      state.vy_valid && state.vx >= threshold &&
      std::all_of(preview_.begin(), preview_.end(),
        [&](const Preview & value) {return value.speed >= s_.dynamic_min_speed_mps;});
    result.active_model = dynamic ? "dynamic" : "kinematic";
    const double target_station = projection.station + std::max(1.0, 0.5 * std::abs(state.vx));
    const Position target = path_.position(target_station);
    result.target_x = target.x();
    result.target_y = target.y();
    result.target_yaw = wrapAngle(path_.tangent(target_station, tangent) + reverse_turn);

    const double first_change = s_.max_steer_rate_radps * std::min(tick_dt, s_.control_dt_s);
    const double next_change = s_.max_steer_rate_radps * s_.prediction_dt_s;
    ModelVector initial = ModelVector::Zero();
    initial(kLateralError) = result.lateral_error_m;
    initial(kHeadingError) = result.heading_error_rad;
    if (dynamic) {
      initial(kCgLateralVelocity) = state.vy + s_.lr_m * state.yaw_rate;
      initial(kYawRate) = state.yaw_rate;
    }
    initial(kAppliedSteering) = applied_;

    if (!buildCost(initial, projection.direction, dynamic)) {
      result.failure_reason = "nonfinite_mpc_matrices";
      return end();
    }
    prepareWarmStart(tick_dt, first_change, next_change, dynamic == dynamic_active_);
    const double remaining_budget = budget - elapsedSeconds(start);
    if (remaining_budget <= 0.0) {
      result.failure_reason = "assembly_deadline";
      return end();
    }
    const c_float * solution = qp_.solve(
      hessian_, linear_, warm_, previous_command_, first_change, next_change,
      remaining_budget, &result);
    if (!solution) {
      return end();
    }
    if (elapsedSeconds(start) >= budget) {
      result.failure_reason = "solver_deadline";
      return end();
    }

    result.steering_rad = std::clamp(
      solution[0], std::max(-s_.max_steer_rad, previous_command_ - first_change),
      std::min(s_.max_steer_rad, previous_command_ + first_change));
    for (int step = 0; step < s_.horizon_steps; ++step) {
      prior_[step] = solution[first_steps_[step]];
    }
    prior_[0] = result.steering_rad;
    previous_command_ = result.steering_rad;
    commands_.push_back({time_, previous_command_});
    previous_front_ = path_.front();
    previous_back_ = path_.back();
    previous_station_ = projection.station;
    previous_length_ = path_.length();
    has_projection_ = true;
    dynamic_active_ = dynamic;
    result.valid = true;
    return end();
  }

private:
  void preparePreview(const Projection & projection, const double vx)
  {
    double station = projection.station;
    double speed = std::abs(vx);
    for (Preview & stage : preview_) {
      const double target_speed = std::max(0.0, projection.direction * path_.speed(station));
      const double next_speed = std::max(
        0.0, speed + std::clamp(target_speed - speed, -3.0 * s_.prediction_dt_s,
          2.0 * s_.prediction_dt_s));
      const double distance = (speed + next_speed) * 0.5 * s_.prediction_dt_s;
      const double remaining_path = std::max(0.0, path_.length() - station);
      const double step_distance = std::min(distance, remaining_path);
      const double curvature = path_.curvature(station + 0.5 * step_distance);
      stage = {step_distance / s_.prediction_dt_s, curvature};
      station += step_distance;
      speed = next_speed;
    }
  }

  double commandBefore(const double time) const
  {
    const auto found = std::upper_bound(
      commands_.begin(), commands_.end(), time,
      [](const double query, const Command & command) {return query < command.time;});
    return found == commands_.begin() ? 0.0 : std::prev(found)->angle;
  }

  void updateActuator(const double dt)
  {
    const double start = time_ - s_.steer_delay_s;
    time_ += dt;
    const double end = time_ - s_.steer_delay_s;
    if (s_.steer_tau_s == 0.0) {
      applied_ = commandBefore(end);
    } else {
      double command = commandBefore(start);
      double cursor = start;
      for (const Command & sample : commands_) {
        if (sample.time <= start) {
          continue;
        }
        if (sample.time >= end) {
          break;
        }
        applied_ = command + (applied_ - command) *
          std::exp(-(sample.time - cursor) / s_.steer_tau_s);
        cursor = sample.time;
        command = sample.angle;
      }
      applied_ = command + (applied_ - command) * std::exp(-(end - cursor) / s_.steer_tau_s);
    }
    while (commands_.size() > 1 && commands_[1].time <= end) {
      commands_.pop_front();
    }
  }

  // During a prediction stage the shifted command interval can contain both issued
  // commands and future moves. Integrate their weights on the prediction grid.
  double delayedCommand(const int step)
  {
    const double dt = s_.prediction_dt_s;
    const double start = step * dt - s_.steer_delay_s;
    const double end = (step + 1) * dt - s_.steer_delay_s;
    delayed_weights_.setZero();
    double history_part = 0.0;
    if (start < 0.0) {
      const double from = time_ + start;
      const double to = time_ + std::min(0.0, end);
      double cursor = from;
      double angle = commandBefore(from);
      for (const Command & command : commands_) {
        if (command.time <= from) {
          continue;
        }
        if (command.time >= to) {
          break;
        }
        history_part += (command.time - cursor) * angle;
        cursor = command.time;
        angle = command.angle;
      }
      history_part += (to - cursor) * angle;
    }
    if (end > 0.0) {
      const double future_start = std::max(0.0, start);
      const int first = std::clamp(static_cast<int>(std::floor(future_start / dt)), 0, step);
      for (int k = first; k <= step && k * dt < end; ++k) {
        const double overlap = std::min(end, (k + 1) * dt) - std::max(future_start, k * dt);
        if (overlap > 0.0) {
          delayed_weights_[first_steps_[k]] += overlap / dt;
        }
      }
    }
    return history_part / dt;
  }

  bool buildCost(ModelVector base, const int direction, const bool dynamic)
  {
    const double dt = s_.prediction_dt_s;
    sensitivity_.setZero();
    hessian_.setZero();
    linear_.setZero();
    for (int k = 0; k < s_.horizon_steps; ++k) {
      const Model model = makeModel(s_, preview_[k], direction, dynamic);
      // Bilinear discretization keeps the small-speed lateral tire mode stable.
      const ModelMatrix left = ModelMatrix::Identity() - (0.5 * dt) * model.a;
      const Eigen::PartialPivLU<ModelMatrix> lu(left);
      ModelMatrix discrete_a = lu.solve(ModelMatrix::Identity() + (0.5 * dt) * model.a);
      ModelVector discrete_b = lu.solve(dt * model.b);
      const ModelVector discrete_bias = lu.solve(dt * model.bias);
      if (s_.steer_tau_s > 0.0) {
        // Exact actuator endpoint and average angle for a held input. The vehicle
        // dynamics use that average, avoiding a sign flip for a fast actuator.
        const double decay_complement = -std::expm1(-dt / s_.steer_tau_s);
        const double carried_angle = s_.steer_tau_s / dt * decay_complement;
        discrete_a.col(kAppliedSteering) += carried_angle * discrete_b;
        discrete_a(kAppliedSteering, kAppliedSteering) = 1.0 - decay_complement;
        discrete_b *= 1.0 - carried_angle;
        discrete_b(kAppliedSteering) = decay_complement;
      }
      const double known_steering = delayedCommand(k);

      base = (discrete_a * base + discrete_b * known_steering + discrete_bias).eval();
      sensitivity_next_.noalias() = discrete_a * sensitivity_;
      sensitivity_next_.noalias() += discrete_b * delayed_weights_.transpose();
      sensitivity_.swap(sensitivity_next_);

      const double terminal = (k == s_.horizon_steps - 1) ? s_.weight_terminal : 1.0;
      addStateCost(kLateralError, base(kLateralError), s_.weight_lateral * dt * terminal);
      addStateCost(kHeadingError, base(kHeadingError), s_.weight_heading * dt * terminal);
      const int move = first_steps_[k];
      hessian_(move, move) += 2.0 * s_.weight_steer * dt;
      linear_[move] -= 2.0 * s_.weight_steer * dt * model.feedforward;
    }

    for (int move = 0; move < moves_; ++move) {
      const double duration = (move == 0) ? s_.control_dt_s : dt;
      const double rate_weight = 2.0 * s_.weight_steer_rate / duration;
      hessian_(move, move) += rate_weight;
      if (move == 0) {
        linear_[move] -= rate_weight * previous_command_;
      } else {
        hessian_(move - 1, move - 1) += rate_weight;
        hessian_(move, move - 1) -= rate_weight;
        hessian_(move - 1, move) -= rate_weight;
      }
    }
    return hessian_.allFinite() && linear_.allFinite();
  }

  void addStateCost(const int index, const double offset, const double weight)
  {
    const auto row = sensitivity_.row(index);
    hessian_.noalias() += (2.0 * weight) * row.transpose() * row;
    linear_.noalias() += (2.0 * weight * offset) * row.transpose();
  }

  void prepareWarmStart(
    const double dt, const double first_change, const double next_change,
    const bool same_model)
  {
    double command = previous_command_;
    int last_move = -1;
    for (int step = 0; step < s_.horizon_steps; ++step) {
      const int move = first_steps_[step];
      if (move == last_move) {
        continue;
      }
      double guess = command;
      if (same_model) {
        const double shifted = std::min(
          static_cast<double>(s_.horizon_steps - 1),
          step + dt / s_.prediction_dt_s);
        const int before = static_cast<int>(shifted);
        const int after = std::min(before + 1, s_.horizon_steps - 1);
        guess = prior_[before] + (shifted - before) * (prior_[after] - prior_[before]);
      }
      const double change = (move == 0) ? first_change : next_change;
      command = std::clamp(
        guess, std::max(-s_.max_steer_rad, command - change),
        std::min(s_.max_steer_rad, command + change));
      warm_[move] = command;
      last_move = move;
    }
  }

  Settings s_;
  ReferencePath path_;
  std::vector<int> first_steps_;
  std::vector<Preview> preview_;
  int moves_;
  QpWorkspace qp_;
  Eigen::Matrix<double, kStateSize, Eigen::Dynamic> sensitivity_, sensitivity_next_;
  Eigen::MatrixXd hessian_;
  Eigen::VectorXd linear_, delayed_weights_, warm_, prior_;
  std::deque<Command> commands_;
  double time_{0.0};
  double applied_{0.0};
  double previous_command_{0.0};
  Position previous_front_{Position::Zero()};
  Position previous_back_{Position::Zero()};
  double previous_station_{0.0};
  double previous_length_{0.0};
  bool has_projection_{false};
  bool dynamic_active_{false};
};

Controller::Controller(const Settings & settings)
{
  validateSettings(settings);
  impl_ = std::make_unique<Impl>(settings);
}

Controller::~Controller() = default;

Result Controller::step(
  const std::vector<ReferencePoint> & reference, const VehicleState & state,
  const double tick_dt_s, const double solve_budget_s)
{
  return impl_->step(reference, state, tick_dt_s, solve_budget_s);
}

void Controller::reset()
{
  impl_->reset();
}

}  // namespace mpc_lateral_controller
