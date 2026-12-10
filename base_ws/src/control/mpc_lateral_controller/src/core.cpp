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
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>

namespace mpc_lateral_controller
{
namespace
{

using Clock = std::chrono::steady_clock;
using Position = Eigen::Vector2d;
constexpr int kStateSize = 5;
using ModelMatrix = Eigen::Matrix<double, kStateSize, kStateSize>;
using ModelVector = Eigen::Matrix<double, kStateSize, 1>;
using detail::PacejkaTireForce;
using ForceSample = detail::TireForceSample;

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
    !positive(s.wheelbase_m) || !nonnegative(s.front_overhang_m) || !positive(s.max_steer_rad) ||
    s.max_steer_rad >= kPi / 2.0 || !positive(s.max_steer_rate_radps) ||
    !nonnegative(s.steer_tau_s) || !nonnegative(s.steer_delay_s) ||
    !positive(s.weight_lateral) || !nonnegative(s.weight_heading) ||
    !nonnegative(s.weight_front_lateral) ||
    !positive(s.weight_steer) || !nonnegative(s.weight_steer_rate) ||
    !positive(s.weight_terminal) || !positive(s.solver_eps_abs) ||
    !positive(s.solver_eps_rel) || s.solver_max_iter <= 0)
  {
    throw std::invalid_argument("invalid MPC horizon, steering limits, weights or solver settings");
  }
  if (s.weight_front_lateral > 0.0 && !positive(s.front_overhang_m)) {
    throw std::invalid_argument("front lateral error cost requires a positive vehicle front overhang");
  }
  if (!positive(s.kinematic_forward_curvature_gain) ||
    !positive(s.wheelbase_m / s.kinematic_forward_curvature_gain))
  {
    throw std::invalid_argument("kinematic forward curvature gain must be finite and positive");
  }

  const auto & speeds = s.steer_rate_weight_speed_mps;
  const auto & weights = s.steer_rate_weight_values;
  if (speeds.size() != weights.size() || speeds.size() == 1 ||
    !std::all_of(speeds.begin(), speeds.end(), nonnegative) ||
    !std::all_of(weights.begin(), weights.end(), nonnegative) ||
    std::adjacent_find(speeds.begin(), speeds.end(), [](double a, double b) {return a >= b;}) !=
    speeds.end())
  {
    throw std::invalid_argument("steering rate weight schedule requires ordered speeds and matching weights");
  }

  const bool pacejka = s.model == "dynamic_pacejka";
  if (s.model != "kinematic" && s.model != "dynamic" && s.model != "dynamic_lut" && !pacejka) {
    throw std::invalid_argument(
            "MPC model must be kinematic, dynamic, dynamic_lut or dynamic_pacejka");
  }
  if (s.model != "kinematic" &&
    (!positive(s.mass_kg) || !positive(s.lf_m) || !positive(s.lr_m) ||
    !positive(s.iz_kgm2) || (!pacejka && (!positive(s.cf_nprad) || !positive(s.cr_nprad))) ||
    !positive(s.dynamic_min_speed_mps) ||
    std::abs(s.lf_m + s.lr_m - s.wheelbase_m) > 0.02 * s.wheelbase_m))
  {
    throw std::invalid_argument("dynamic MPC requires measured mass, axle geometry, inertia and tire stiffness");
  }
  if (s.model == "dynamic_lut" &&
    (!positive(s.tire_lut_min_speed_mps) || !positive(s.tire_lut_max_speed_mps) ||
    s.tire_lut_max_speed_mps <= std::max(s.dynamic_min_speed_mps, s.tire_lut_min_speed_mps)))
  {
    throw std::invalid_argument("LUT MPC requires an explicit calibrated speed interval");
  }
  if (pacejka && (!positive(s.pacejka_min_speed_mps) || !positive(s.pacejka_max_speed_mps) ||
    s.pacejka_max_speed_mps <=
    std::max(s.dynamic_min_speed_mps, s.pacejka_min_speed_mps) + kDynamicHysteresisMps))
  {
    throw std::invalid_argument(
            "Pacejka MPC requires a calibrated speed interval covering its entry hysteresis");
  }
  if (!std::isfinite(s.pacejka_max_yaw_bias_radps2) || s.pacejka_max_yaw_bias_radps2 < 0.0) {
    throw std::invalid_argument("Pacejka yaw correction limit must be finite and nonnegative");
  }
  if (!nonnegative(s.pacejka_weight_steer)) {
    throw std::invalid_argument("Pacejka steering penalty must be finite and nonnegative");
  }
  if (pacejka &&
    (!std::isfinite(s.pacejka_body_yaw_moment_offset_m) ||
    std::abs(s.pacejka_body_yaw_moment_offset_m) >= s.wheelbase_m ||
    s.pacejka_body_yaw_moment_offset_m <= -s.lf_m ||
    s.pacejka_body_yaw_moment_offset_m >= s.lr_m))
  {
    throw std::invalid_argument("Pacejka body yaw moment offset must be finite and inside the axle span");
  }
  if (s.model == "dynamic" &&
    (!std::isfinite(s.linear_body_yaw_moment_offset_m) ||
    s.linear_body_yaw_moment_offset_m <= -s.lf_m ||
    s.linear_body_yaw_moment_offset_m >= s.lr_m))
  {
    throw std::invalid_argument("Linear body yaw moment offset must be finite and inside the axle span");
  }
  if (s.pacejka_linear_support_fallback &&
    (!pacejka || !positive(s.cf_nprad) || !positive(s.cr_nprad) ||
    !std::isfinite(s.linear_body_yaw_moment_offset_m) ||
    s.linear_body_yaw_moment_offset_m <= -s.lf_m ||
    s.linear_body_yaw_moment_offset_m >= s.lr_m))
  {
    throw std::invalid_argument("Pacejka linear fallback requires a calibrated linear bicycle");
  }
}

double steerRateWeight(const Settings & settings, double vx)
{
  const auto & speeds = settings.steer_rate_weight_speed_mps;
  const auto & weights = settings.steer_rate_weight_values;
  if (speeds.empty()) {
    return settings.weight_steer_rate;
  }

  const double speed = std::abs(vx);
  const auto upper = std::lower_bound(speeds.begin(), speeds.end(), speed);
  if (upper == speeds.begin()) {
    return weights.front();
  }
  if (upper == speeds.end()) {
    return weights.back();
  }
  const auto hi = upper - speeds.begin();
  const auto lo = hi - 1;
  const double fraction = (speed - speeds[lo]) / (speeds[hi] - speeds[lo]);
  return (1.0 - fraction) * weights[lo] + fraction * weights[hi];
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
  const Settings & s, const Preview & preview, const int direction, const bool dynamic,
  const double linear_yaw_offset)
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
    const double front_arm = s.lf_m + linear_yaw_offset;
    const double rear_arm = s.lr_m - linear_yaw_offset;
    const double lateral_coupling = s.lr_m * rear - s.lf_m * front;
    model.a(kLateralError, kCgLateralVelocity) = 1.0;
    model.a(kLateralError, kYawRate) = -s.lr_m;
    model.a(kHeadingError, kYawRate) = 1.0;
    model.a(kCgLateralVelocity, kCgLateralVelocity) = -(front + rear) / (s.mass_kg * speed);
    model.a(kCgLateralVelocity, kYawRate) = lateral_coupling / (s.mass_kg * speed) - speed;
    model.a(kYawRate, kCgLateralVelocity) = (rear_arm * rear - front_arm * front) / (s.iz_kgm2 * speed);
    model.a(kYawRate, kYawRate) =
      -(front_arm * s.lf_m * front + rear_arm * s.lr_m * rear) / (s.iz_kgm2 * speed);
    model.b(kCgLateralVelocity) = front / s.mass_kg;
    model.b(kYawRate) = front_arm * front / s.iz_kgm2;
    model.feedforward = curvature * (
      s.wheelbase_m + s.mass_kg * speed * speed / s.wheelbase_m *
      (rear_arm / front - front_arm / rear));
  } else {
    // Fit forward yaw response to the actual wheel-angle signal without changing vehicle geometry.
    const double curvature_gain = direction > 0 ? s.kinematic_forward_curvature_gain : 1.0;
    const double v_over_l = direction * speed * curvature_gain / s.wheelbase_m;
    const double nominal_steering = std::clamp(
      std::atan(direction * s.wheelbase_m * curvature / curvature_gain),
      -s.max_steer_rad, s.max_steer_rad);
    const double tangent = std::tan(nominal_steering);
    const double slope = v_over_l * (1.0 + tangent * tangent);
    model.b(kHeadingError) = slope;
    model.bias(kHeadingError) += v_over_l * tangent - slope * nominal_steering;
    model.feedforward = nominal_steering;
  }
  model.feedforward = std::clamp(model.feedforward, -s.max_steer_rad, s.max_steer_rad);

  return model;
}

class InterpolatedTireForce
{
public:
  explicit InterpolatedTireForce(const TireForceCurve & samples)
  : slip_(samples.slip_rad), force_(samples.force_n), slope_(slip_.size())
  {
    const std::size_t n = slip_.size();
    if (n < 3 || force_.size() != n || !(slip_.front() < 0.0 && slip_.back() > 0.0) ||
      !std::all_of(force_.begin(), force_.end(), [](double value) {return std::isfinite(value);}))
    {
      throw std::invalid_argument("each axle LUT needs paired finite samples spanning zero slip");
    }

    std::vector<double> gap(n - 1), secant(n - 1);
    for (std::size_t i = 0; i + 1 < n; ++i) {
      gap[i] = slip_[i + 1] - slip_[i];
      secant[i] = (force_[i + 1] - force_[i]) / gap[i];
      if (!positive(gap[i]) || !std::isfinite(secant[i])) {
        throw std::invalid_argument("LUT slip knots must be finite and strictly increasing");
      }
    }
    slope_.front() = secant.front();
    slope_.back() = secant.back();
    for (std::size_t i = 1; i + 1 < n; ++i) {
      const double before = secant[i - 1], after = secant[i];
      if (before == 0.0 || after == 0.0 || std::signbit(before) != std::signbit(after)) {
        continue;
      }
      const double w_before = 2.0 * gap[i] + gap[i - 1];
      const double w_after = gap[i] + 2.0 * gap[i - 1];
      slope_[i] = (w_before + w_after) / (w_before / before + w_after / after);
      if (!std::isfinite(slope_[i])) {
        throw std::invalid_argument("nonfinite LUT interpolation slope");
      }
    }
    if (!positive(at(0.0)->slope)) {
      throw std::invalid_argument("LUT requires a positive signed restoring force slope at zero slip");
    }
  }

  std::optional<ForceSample> at(const double slip) const
  {
    if (!std::isfinite(slip) || slip < slip_.front() || slip > slip_.back()) {
      return std::nullopt;
    }
    const auto upper = std::upper_bound(slip_.begin(), slip_.end(), slip);
    const std::size_t i = std::min<std::size_t>(upper - slip_.begin() - 1, slip_.size() - 2);
    const double width = slip_[i + 1] - slip_[i];
    const double t = (slip - slip_[i]) / width;
    const double change = force_[i + 1] - force_[i];
    // Shape-preserving Hermite interpolation keeps the force and its first derivative
    // continuous while preventing new force peaks between two measured knots.
    const double c1 = width * slope_[i];
    const double c2 = 3.0 * change - 2.0 * c1 - width * slope_[i + 1];
    const double c3 = -2.0 * change + c1 + width * slope_[i + 1];
    return ForceSample{
      force_[i] + t * (c1 + t * (c2 + t * c3)),
      (c1 + t * (2.0 * c2 + 3.0 * t * c3)) / width};
  }

private:
  std::vector<double> slip_, force_, slope_;
};

struct RolloutStep
{
  ModelVector state;
  ModelMatrix a;
  ModelVector b;

  RolloutStep offset(const RolloutStep & rate, const double dt) const
  {
    return {state + dt * rate.state, a + dt * rate.a, b + dt * rate.b};
  }
};

class NonlinearBicycle
{
public:
  explicit NonlinearBicycle(const Settings & settings)
  : s_(settings),
    front_(tireForce(s_.front_tire_lut, s_.front_pacejka)),
    rear_(tireForce(s_.rear_tire_lut, s_.rear_pacejka))
  {
    constexpr double max_substep_s = 0.01;
    const double count = std::ceil(s_.prediction_dt_s / max_substep_s);
    if (count > 100.0) {
      throw std::invalid_argument("nonlinear MPC step exceeds the supported integration horizon");
    }
    substeps_ = static_cast<int>(count);
    substep_s_ = s_.prediction_dt_s / substeps_;
    actuator_carry_.resize(2 * substeps_ + 1, 0.0);
    if (s_.steer_tau_s > 0.0) {
      for (std::size_t i = 0; i < actuator_carry_.size(); ++i) {
        actuator_carry_[i] = std::exp(-0.5 * i * substep_s_ / s_.steer_tau_s);
      }
    }
  }

  // The control passed in is the same delay-weighted held command used by the linear models.
  bool step(
    const Preview & preview, const ModelVector & initial, const double control,
    RolloutStep & result, const double yaw_bias) const
  {
    const double dt = substep_s_;
    const auto sample = [&](const RolloutStep & at, const int index, RolloutStep & rate) {
      const double carry = actuator_carry_[index];
      const double steering = carry * initial(kAppliedSteering) + (1.0 - carry) * control;
      return derivative(preview, at, steering, carry, rate, yaw_bias);
    };
    result = {initial, ModelMatrix::Identity(), ModelVector::Zero()};
    for (int i = 0; i < substeps_; ++i) {
      RolloutStep start, first_midpoint, second_midpoint, end;
      if (!sample(result, 2 * i, start) ||
        !sample(result.offset(start, dt / 2.0), 2 * i + 1, first_midpoint) ||
        !sample(result.offset(first_midpoint, dt / 2.0), 2 * i + 1, second_midpoint) ||
        !sample(result.offset(second_midpoint, dt), 2 * i + 2, end))
      {
        return false;
      }
      result = result.offset(start, dt / 6.0).offset(first_midpoint, dt / 3.0)
        .offset(second_midpoint, dt / 3.0).offset(end, dt / 6.0);
    }
    // Verify the resulting state too: it is not generally the last RK4 sample.
    RolloutStep end;
    if (!sample(result, 2 * substeps_, end)) {
      return false;
    }
    const double decay = actuator_carry_.back();
    result.state(kAppliedSteering) =
      decay * initial(kAppliedSteering) + (1.0 - decay) * control;
    result.a(kAppliedSteering, kAppliedSteering) = decay;
    result.b(kAppliedSteering) = 1.0 - decay;
    return result.state.allFinite() && result.a.allFinite() && result.b.allFinite();
  }

  bool supportsInitialSlip(const Preview & preview, const ModelVector & state) const
  {
    RolloutStep rate;
    return derivative(preview, {state, ModelMatrix::Zero(), ModelVector::Zero()},
      state(kAppliedSteering), 1.0, rate);
  }

  std::optional<double> nominalYawAcceleration(
    double vx, double cg_vy, double yaw_rate, double steering) const
  {
    ModelVector state = ModelVector::Zero();
    state(kCgLateralVelocity) = cg_vy;
    state(kYawRate) = yaw_rate;
    RolloutStep rate;
    if (!derivative({vx, 0.0}, {state, ModelMatrix::Zero(), ModelVector::Zero()},
        steering, 1.0, rate))
    {
      return std::nullopt;
    }
    return rate.state(kYawRate);
  }

private:
  using TireForce = std::variant<InterpolatedTireForce, PacejkaTireForce>;

  TireForce tireForce(const TireForceCurve & samples, const PacejkaParameters & parameters) const
  {
    if (s_.model == "dynamic_pacejka") {
      return PacejkaTireForce(parameters);
    }
    return InterpolatedTireForce(samples);
  }

  static std::optional<ForceSample> tireAt(const TireForce & tire, const double slip)
  {
    return std::visit([slip](const auto & curve) {return curve.at(slip);}, tire);
  }

  bool derivative(
    const Preview & preview, const RolloutStep & at, const double steering, const double carry,
    RolloutStep & rate, const double yaw_bias = 0.0) const
  {
    const double vx = preview.speed;
    const double vy = at.state(kCgLateralVelocity);
    const double r = at.state(kYawRate);
    const double v_front = vy + s_.lf_m * r;
    const double v_rear = vy - s_.lr_m * r;
    const auto front = tireAt(front_, steering - std::atan2(v_front, vx));
    const auto rear = tireAt(rear_, -std::atan2(v_rear, vx));
    if (!front || !rear) {
      return false;
    }

    const double cos_steer = std::cos(steering);
    const double front_force = front->force * cos_steer;
    const double front_vy = -front->slope * cos_steer * vx / (vx * vx + v_front * v_front);
    const double rear_vy = -rear->slope * vx / (vx * vx + v_rear * v_rear);
    const double front_r = s_.lf_m * front_vy;
    const double rear_r = -s_.lr_m * rear_vy;
    const double front_steer = front->slope * cos_steer - front->force * std::sin(steering);
    const double path_rotation = -vx * preview.curvature * preview.curvature;

    const double lever = s_.model == "dynamic_pacejka" ?
      s_.pacejka_body_yaw_moment_offset_m : 0.0;
    const double front_yaw_arm = s_.lf_m + lever;
    const double rear_yaw_arm = s_.lr_m - lever;

    rate.state.setZero();
    rate.state(kLateralError) = vx * at.state(kHeadingError) + vy - s_.lr_m * r;
    rate.state(kHeadingError) = r - vx * preview.curvature + path_rotation * at.state(kLateralError);
    rate.state(kCgLateralVelocity) = (front_force + rear->force) / s_.mass_kg - vx * r;
    rate.state(kYawRate) = (front_yaw_arm * front_force - rear_yaw_arm * rear->force) / s_.iz_kgm2 + yaw_bias;

    ModelMatrix df = ModelMatrix::Zero();
    df(kLateralError, kHeadingError) = vx;
    df(kLateralError, kCgLateralVelocity) = 1.0;
    df(kLateralError, kYawRate) = -s_.lr_m;
    df(kHeadingError, kLateralError) = path_rotation;
    df(kHeadingError, kYawRate) = 1.0;
    df(kCgLateralVelocity, kCgLateralVelocity) = (front_vy + rear_vy) / s_.mass_kg;
    df(kCgLateralVelocity, kYawRate) = (front_r + rear_r) / s_.mass_kg - vx;
    df(kYawRate, kCgLateralVelocity) = (front_yaw_arm * front_vy - rear_yaw_arm * rear_vy) / s_.iz_kgm2;
    df(kYawRate, kYawRate) = (front_yaw_arm * front_r - rear_yaw_arm * rear_r) / s_.iz_kgm2;
    rate.a.noalias() = df * at.a;
    rate.b.noalias() = df * at.b;
    const double steering_vy = front_steer / s_.mass_kg;
    const double steering_r = front_yaw_arm * front_steer / s_.iz_kgm2;
    rate.a(kCgLateralVelocity, kAppliedSteering) += carry * steering_vy;
    rate.a(kYawRate, kAppliedSteering) += carry * steering_r;
    rate.b(kCgLateralVelocity) += (1.0 - carry) * steering_vy;
    rate.b(kYawRate) += (1.0 - carry) * steering_r;
    return true;
  }

  const Settings & s_;
  const TireForce front_, rear_;
  int substeps_{0};
  double substep_s_{0.0};
  std::vector<double> actuator_carry_;
};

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

namespace detail
{

PacejkaTireForce::PacejkaTireForce(const PacejkaParameters & parameters)
: parameters_(parameters), stiffness_nprad_(parameters.zeroSlipStiffness())
{
  const auto & p = parameters_;
  if (!positive(p.b_per_rad) || !positive(p.c) || p.c > 2.0 || !positive(p.d_n) ||
    !std::isfinite(p.e) || p.e > 1.0 || !positive(stiffness_nprad_) ||
    !(p.min_slip_rad > -kPi / 2.0 && p.min_slip_rad < 0.0 &&
    p.max_slip_rad > 0.0 && p.max_slip_rad < kPi / 2.0) ||
    !at(p.min_slip_rad) || !at(p.max_slip_rad))
  {
    throw std::invalid_argument("each Pacejka axle needs finite restoring parameters and signed slip support");
  }
}

std::optional<TireForceSample> PacejkaTireForce::at(const double slip_rad) const
{
  const auto & p = parameters_;
  if (!std::isfinite(slip_rad) || slip_rad < p.min_slip_rad || slip_rad > p.max_slip_rad) {
    return std::nullopt;
  }

  const double scaled_slip = p.b_per_rad * slip_rad;
  // Write x - E*(x - atan(x)) in this form to avoid cancellation near E = 1.
  const double argument = (1.0 - p.e) * scaled_slip + p.e * std::atan(scaled_slip);
  const double angle = p.c * std::atan(argument);
  const double argument_slope = (1.0 - p.e) + p.e / (1.0 + scaled_slip * scaled_slip);
  const double force = p.d_n * std::sin(angle);
  const double slope = stiffness_nprad_ * std::cos(angle) *
    (argument_slope / (1.0 + argument * argument));
  if (!std::isfinite(argument) || !std::isfinite(force) || !std::isfinite(slope)) {
    return std::nullopt;
  }
  return TireForceSample{force, slope};
}

}  // namespace detail

namespace
{

struct NonlinearFailures
{
  const char * speed;
  const char * state;
  const char * nominal;
  const char * solution;
};

constexpr NonlinearFailures kLutFailures{
  "tire_lut_speed_outside_support", "tire_lut_state_unavailable",
  "tire_lut_nominal_outside_support", "tire_lut_solution_outside_support"};
constexpr NonlinearFailures kPacejkaFailures{
  "pacejka_speed_outside_support", "pacejka_state_unavailable",
  "pacejka_nominal_outside_support", "pacejka_solution_outside_support"};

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
    warm_(moves_), command_(moves_), trial_(moves_), prior_(s_.horizon_steps)
  {
    if (s_.model == "dynamic_pacejka" || s_.model == "dynamic_lut") {
      nonlinear_.emplace(s_);
    }
    if (s_.model == "dynamic_pacejka") {
      // The preview feedforward uses the selected force law's small-slip stiffness.
      s_.cf_nprad = s_.front_pacejka.zeroSlipStiffness();
      s_.cr_nprad = s_.rear_pacejka.zeroSlipStiffness();
    }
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
    applied_steering_history_.clear();
    time_ = 0.0;
    applied_ = 0.0;
    previous_command_ = 0.0;
    prior_.setZero();
    has_projection_ = false;
    dynamic_active_ = false;
    nonlinear_active_ = false;
    yaw_observations_.clear();
    yaw_bias_ = 0.0;
    filtered_yaw_bias_ = 0.0;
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
    const bool pacejka = s_.model == "dynamic_pacejka";
    const auto & failures = pacejka ? kPacejkaFailures : kLutFailures;
    const double support_min = pacejka ? s_.pacejka_min_speed_mps : s_.tire_lut_min_speed_mps;
    const double support_max = pacejka ? s_.pacejka_max_speed_mps : s_.tire_lut_max_speed_mps;
    const double dynamic_min = nonlinear_ ? std::max(s_.dynamic_min_speed_mps, support_min) :
      s_.dynamic_min_speed_mps;
    const double threshold = dynamic_min +
      (dynamic_active_ ? 0.0 : kDynamicHysteresisMps);
    if (nonlinear_ && projection.direction > 0 &&
      (state.vx > support_max ||
      std::any_of(preview_.begin(), preview_.end(),
        [support_max](const Preview & value) {return value.speed > support_max;})))
    {
      result.active_model = s_.model;
      result.failure_reason = failures.speed;
      return end();
    }
    if (nonlinear_ && projection.direction > 0 && state.vx >= threshold && !state.vy_valid) {
      result.active_model = s_.model;
      result.failure_reason = failures.state;
      return end();
    }
    int dynamic_steps = 0;
    if (s_.model != "kinematic" && projection.direction > 0 &&
      state.vy_valid && state.vx >= threshold)
    {
      const auto first_low_speed = std::find_if(preview_.begin(), preview_.end(),
        [dynamic_min](const Preview & value) {return !(value.speed >= dynamic_min);});
      if (s_.mixed_speed_preview || first_low_speed == preview_.end()) {
        // A later rise in planned speed cannot re-enter the dynamic model in this rollout.
        dynamic_steps = static_cast<int>(first_low_speed - preview_.begin());
      }
    }
    const bool dynamic = dynamic_steps > 0;
    bool use_nonlinear = dynamic && nonlinear_.has_value();
    result.active_model = dynamic ? s_.model : "kinematic";
    if (pacejka && s_.pacejka_max_yaw_bias_radps2 > 0.0) {
      updateYawBias(state, use_nonlinear);
      result.pacejka_yaw_bias_radps2 = yaw_bias_;
    }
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

    prepareWarmStart(tick_dt, first_change, next_change,
      dynamic == dynamic_active_ && use_nonlinear == nonlinear_active_);
    const double rate_weight = steerRateWeight(s_, state.vx);
    const bool recover_anchor = use_nonlinear && pacejka && s_.pacejka_recover_warm_start;
    bool cost_ready = buildCost(initial, projection.direction, dynamic_steps, use_nonlinear, rate_weight) ||
      (recover_anchor && recoverPacejkaAnchor(
        initial, projection.direction, dynamic_steps, rate_weight,
        first_change, next_change, start, budget, result));
    if (!cost_ready && use_nonlinear && s_.pacejka_linear_support_fallback &&
      elapsedSeconds(start) < budget)
    {
      // Use the independently calibrated linear model for this tick. Unsupported
      // speed, stale state and deadlines still follow the existing failure policy.
      use_nonlinear = false;
      result.active_model = "dynamic";
      prepareWarmStart(tick_dt, first_change, next_change, dynamic_active_ && !nonlinear_active_);
      cost_ready = buildCost(initial, projection.direction, dynamic_steps, false, rate_weight);
    }
    if (!cost_ready) {
      result.failure_reason = use_nonlinear ? failures.nominal : "nonfinite_mpc_matrices";
      if (recover_anchor && elapsedSeconds(start) >= budget) {
        result.failure_reason = "assembly_deadline";
      }
      return end();
    }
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
    command_ = Eigen::Map<const Eigen::Matrix<c_float, Eigen::Dynamic, 1>>(
      solution, moves_).cast<double>();
    if (use_nonlinear && pacejka) {
      // Remove OSQP's angle/rate feasibility tolerance from the applied Pacejka sequence.
      boundSequence(command_, first_change, next_change);
    } else {
      command_[0] = boundSteering(command_[0], previous_command_, first_change);
    }
    double qp_step_fraction = 1.0;
    if (use_nonlinear && !checkNonlinearSolution(initial, command_, dynamic_steps, start, budget)) {
      if (!pacejka || !backtrackPacejka(
          initial, dynamic_steps, first_change, next_change, start, budget, qp_step_fraction))
      {
        result.failure_reason = pacejka && elapsedSeconds(start) >= budget ?
          "solver_deadline" : failures.solution;
        return end();
      }
    }
    if (elapsedSeconds(start) >= budget) {
      result.failure_reason = "solver_deadline";
      return end();
    }

    result.steering_rad = command_[0];
    result.qp_step_fraction = qp_step_fraction;
    for (int step = 0; step < s_.horizon_steps; ++step) {
      prior_[step] = command_[first_steps_[step]];
    }
    previous_command_ = result.steering_rad;
    commands_.push_back({time_, previous_command_});
    previous_front_ = path_.front();
    previous_back_ = path_.back();
    previous_station_ = projection.station;
    previous_length_ = path_.length();
    has_projection_ = true;
    dynamic_active_ = dynamic;
    nonlinear_active_ = use_nonlinear;
    result.valid = true;
    return end();
  }

private:
  struct YawObservation
  {
    double time_s;
    double measured_rate;
    double nominal_acceleration;
    double integrated_nominal_rate;
  };

  void updateYawBias(const VehicleState & state, const bool use_nonlinear)
  {
    constexpr double window_s = 0.20;
    constexpr double smoothing_s = 0.20;
    constexpr double max_gap_s = 0.075;
    const double stamp = state.motion_sample_time_s;
    const double yaw_rate = state.motion_sample_yaw_rate;
    const auto clear = [&]() {
      yaw_observations_.clear();
      filtered_yaw_bias_ = 0.0;
      yaw_bias_ = 0.0;
    };
    if (!use_nonlinear || !positive(stamp) || !std::isfinite(yaw_rate)) {
      clear();
      return;
    }
    if (!yaw_observations_.empty() && stamp == yaw_observations_.back().time_s) {
      return;
    }
    const double cg_vy = state.vy + s_.lr_m * state.yaw_rate;
    const auto steering = state.motion_sample_steering_rad ?
      state.motion_sample_steering_rad : appliedAtAge(state.motion_sample_age_s);
    const auto nominal = steering ?
      nonlinear_->nominalYawAcceleration(state.vx, cg_vy, yaw_rate, *steering) : std::nullopt;
    if (!nominal) {
      clear();
      return;
    }
    double dt = 0.0;
    double integrated = 0.0;
    if (!yaw_observations_.empty()) {
      const auto & previous = yaw_observations_.back();
      dt = stamp - previous.time_s;
      if (!positive(dt) || dt > max_gap_s) {
        clear();
      } else {
        integrated = previous.integrated_nominal_rate +
          0.5 * dt * (previous.nominal_acceleration + *nominal);
      }
    }
    yaw_observations_.push_back({stamp, yaw_rate, *nominal, integrated});
    const double start = stamp - window_s;
    while (yaw_observations_.size() > 2 && yaw_observations_[1].time_s <= start) {
      yaw_observations_.pop_front();
    }
    const auto & before = yaw_observations_.front();
    if (before.time_s > start) {
      return;
    }
    const auto & after = yaw_observations_[1];
    const double elapsed = start - before.time_s;
    const double fraction = elapsed / (after.time_s - before.time_s);
    const double measured_at_start = before.measured_rate +
      fraction * (after.measured_rate - before.measured_rate);
    const double nominal_at_start = before.integrated_nominal_rate +
      elapsed * (before.nominal_acceleration +
      0.5 * fraction * (after.nominal_acceleration - before.nominal_acceleration));
    const double innovation = (yaw_rate - measured_at_start - integrated + nominal_at_start) /
      window_s;
    filtered_yaw_bias_ += -std::expm1(-dt / smoothing_s) * (innovation - filtered_yaw_bias_);
    yaw_bias_ = std::clamp(filtered_yaw_bias_,
      -s_.pacejka_max_yaw_bias_radps2, s_.pacejka_max_yaw_bias_radps2);
  }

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

  std::optional<double> appliedAtAge(const double age_s) const
  {
    if (!nonnegative(age_s) || applied_steering_history_.empty()) {
      return std::nullopt;
    }
    const double sample_time = time_ - age_s;
    const auto after = std::lower_bound(
      applied_steering_history_.begin(), applied_steering_history_.end(), sample_time,
      [](const Command & sample, const double t) {return sample.time < t;});
    if (after == applied_steering_history_.end()) {
      return std::nullopt;
    }
    if (sample_time == after->time) {
      return after->angle;
    }
    if (after == applied_steering_history_.begin()) {
      return std::nullopt;
    }
    const auto before = std::prev(after);
    const double fraction = (sample_time - before->time) / (after->time - before->time);
    return before->angle + fraction * (after->angle - before->angle);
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
    if (s_.pacejka_max_yaw_bias_radps2 > 0.0) {
      applied_steering_history_.push_back({time_, applied_});
      while (applied_steering_history_.size() > 2 &&
        applied_steering_history_[1].time < time_ - 0.12)
      {
        applied_steering_history_.pop_front();
      }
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

  // Re-roll the proposed sequence before publication. The QP linearization can
  // otherwise predict a supported slip even when the nonlinear rollout leaves it.
  bool checkNonlinearSolution(
    ModelVector state, const Eigen::VectorXd & sequence, const int dynamic_steps,
    const Clock::time_point start, const double budget)
  {
    const bool watch_deadline = s_.model == "dynamic_pacejka";
    for (int k = 0; k < dynamic_steps; ++k) {
      if (watch_deadline && elapsedSeconds(start) >= budget) {
        return false;
      }
      double control = delayedCommand(k) + delayed_weights_[0] * sequence[0];
      for (int move = 1; move < moves_; ++move) {
        control += delayed_weights_[move] * sequence[move];
      }
      RolloutStep next;
      if (!nonlinear_->step(preview_[k], state, control, next, yaw_bias_)) {
        return false;
      }
      state = next.state;
    }
    return true;
  }

  double boundSteering(const double guess, const double last, const double change) const
  {
    return std::clamp(
      guess, std::max(-s_.max_steer_rad, last - change), std::min(s_.max_steer_rad, last + change));
  }

  void boundSequence(
    Eigen::VectorXd & sequence, const double first_change, const double next_change) const
  {
    double last = previous_command_;
    for (int move = 0; move < moves_; ++move) {
      sequence[move] = boundSteering(sequence[move], last, move == 0 ? first_change : next_change);
      last = sequence[move];
    }
  }

  bool recoverPacejkaAnchor(
    const ModelVector & initial, const int direction, const int dynamic_steps, const double rate_weight,
    const double first_change, const double next_change, const Clock::time_point start,
    const double budget, Result & result)
  {
    const auto deadline = start +
      std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(budget));
    if (Clock::now() >= deadline || !nonlinear_->supportsInitialSlip(preview_.front(), initial)) {
      return false;
    }

    // Changing future commands cannot fix unsupported slip at the current applied angle.
    // Test each alternate on the same modeled prefix and within the same signed bounds.
    warm_.setConstant(previous_command_);
    if (buildCost(initial, direction, dynamic_steps, true, rate_weight, &deadline)) {
      result.pacejka_anchor_retry = 1;
      return true;
    }
    if (Clock::now() >= deadline) {
      return false;
    }
    warm_.setZero();
    boundSequence(warm_, 0.5 * first_change, 0.5 * next_change);
    if (!buildCost(initial, direction, dynamic_steps, true, rate_weight, &deadline)) {
      return false;
    }
    result.pacejka_anchor_retry = 2;
    return true;
  }

  bool backtrackPacejka(
    const ModelVector & initial, const int dynamic_steps, const double first_change, const double next_change,
    const Clock::time_point start, const double budget, double & qp_step_fraction)
  {
    // The anchor used for linearization must itself be admissible, without projection.
    double last = previous_command_;
    for (int move = 0; move < moves_; ++move) {
      const double change = move == 0 ? first_change : next_change;
      if (!std::isfinite(warm_[move]) || warm_[move] != boundSteering(warm_[move], last, change)) {
        return false;
      }
      last = warm_[move];
    }
    if (!checkNonlinearSolution(initial, warm_, dynamic_steps, start, budget)) {
      return false;
    }

    constexpr int max_attempts = 8;
    double fraction = 0.5;
    for (int attempt = 0; attempt < max_attempts && elapsedSeconds(start) < budget; ++attempt) {
      trial_ = warm_ + fraction * (command_ - warm_);
      // The constraints are convex. Reapply the bounds for floating-point roundoff.
      boundSequence(trial_, first_change, next_change);
      if (checkNonlinearSolution(initial, trial_, dynamic_steps, start, budget)) {
        command_.swap(trial_);
        qp_step_fraction = fraction;
        return true;
      }
      fraction *= 0.5;
    }
    if (elapsedSeconds(start) >= budget) {
      return false;
    }
    command_ = warm_;
    qp_step_fraction = 0.0;
    return true;
  }

  RolloutStep discretizeLinear(const Model & model) const
  {
    const double dt = s_.prediction_dt_s;
    // Bilinear discretization keeps the small-speed lateral tire mode stable.
    const ModelMatrix left = ModelMatrix::Identity() - (0.5 * dt) * model.a;
    const Eigen::PartialPivLU<ModelMatrix> lu(left);
    RolloutStep output{
      lu.solve(dt * model.bias), lu.solve(ModelMatrix::Identity() + (0.5 * dt) * model.a),
      lu.solve(dt * model.b)};
    if (s_.steer_tau_s > 0.0) {
      // Exact actuator endpoint and average angle for a held input.
      const double decay_complement = -std::expm1(-dt / s_.steer_tau_s);
      const double carried_angle = s_.steer_tau_s / dt * decay_complement;
      output.a.col(kAppliedSteering) += carried_angle * output.b;
      output.a(kAppliedSteering, kAppliedSteering) = 1.0 - decay_complement;
      output.b *= 1.0 - carried_angle;
      output.b(kAppliedSteering) = decay_complement;
    }
    return output;
  }

  bool buildCost(ModelVector base, const int direction, const int dynamic_steps, const bool use_nonlinear,
    const double steer_rate_weight, const Clock::time_point * deadline = nullptr)
  {
    const double dt = s_.prediction_dt_s;
    const double front_arm = direction * (s_.wheelbase_m + s_.front_overhang_m);
    const double linear_yaw_offset = use_nonlinear ? 0.0 : s_.linear_body_yaw_moment_offset_m;
    ModelVector nominal = base;
    sensitivity_.setZero();
    hessian_.setZero();
    linear_.setZero();
    for (int k = 0; k < s_.horizon_steps; ++k) {
      if (deadline && Clock::now() >= *deadline) {
        return false;
      }
      const bool dynamic_stage = k < dynamic_steps;
      const bool nonlinear_stage = dynamic_stage && use_nonlinear;
      const Model model = makeModel(s_, preview_[k], direction, dynamic_stage, linear_yaw_offset);
      const double known_steering = delayedCommand(k);
      RolloutStep discrete;
      if (nonlinear_stage) {
        const double anchor_steering = known_steering + delayed_weights_.dot(warm_);
        if (!nonlinear_->step(preview_[k], nominal, anchor_steering, discrete, yaw_bias_)) {
          return false;
        }
        // Center the affine model at the nonlinear state and shifted command plan.
        const ModelVector next_nominal = discrete.state;
        discrete.state.noalias() -= discrete.a * nominal;
        discrete.state -= discrete.b * anchor_steering;
        nominal = next_nominal;
      } else {
        discrete = discretizeLinear(model);
      }

      base = (discrete.a * base + discrete.b * known_steering + discrete.state).eval();
      sensitivity_next_.noalias() = discrete.a * sensitivity_;
      sensitivity_next_.noalias() += discrete.b * delayed_weights_.transpose();
      sensitivity_.swap(sensitivity_next_);

      const double terminal = (k == s_.horizon_steps - 1) ? s_.weight_terminal : 1.0;
      addStateCost(kLateralError, base(kLateralError), s_.weight_lateral * dt * terminal);
      addStateCost(kHeadingError, base(kHeadingError), s_.weight_heading * dt * terminal);
      if (s_.weight_front_lateral > 0.0) {
        // Small-angle front-bumper cross-track error relative to a rigid rear-axle reference.
        const auto front_row = sensitivity_.row(kLateralError) +
          front_arm * sensitivity_.row(kHeadingError);
        const double front_offset = base(kLateralError) + front_arm * base(kHeadingError);
        addStateCost(front_row, front_offset, s_.weight_front_lateral * dt * terminal);
      }
      const int move = first_steps_[k];
      const double steer_weight = nonlinear_stage && s_.pacejka_weight_steer > 0.0 ?
        s_.pacejka_weight_steer : s_.weight_steer;
      hessian_(move, move) += 2.0 * steer_weight * dt;
      linear_[move] -= 2.0 * steer_weight * dt * model.feedforward;
    }

    for (int move = 0; move < moves_; ++move) {
      const double duration = (move == 0) ? s_.control_dt_s : dt;
      const double rate_weight = 2.0 * steer_rate_weight / duration;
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
    addStateCost(sensitivity_.row(index), offset, weight);
  }

  template<typename Derived>
  void addStateCost(const Eigen::MatrixBase<Derived> & row, const double offset, const double weight)
  {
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
      command = boundSteering(guess, command, change);
      warm_[move] = command;
      last_move = move;
    }
  }

  Settings s_;
  std::optional<NonlinearBicycle> nonlinear_;
  ReferencePath path_;
  std::vector<int> first_steps_;
  std::vector<Preview> preview_;
  int moves_;
  QpWorkspace qp_;
  Eigen::Matrix<double, kStateSize, Eigen::Dynamic> sensitivity_, sensitivity_next_;
  Eigen::MatrixXd hessian_;
  Eigen::VectorXd linear_, delayed_weights_, warm_, command_, trial_, prior_;
  std::deque<Command> commands_;
  std::deque<Command> applied_steering_history_;
  std::deque<YawObservation> yaw_observations_;
  double yaw_bias_{0.0};
  double filtered_yaw_bias_{0.0};
  double time_{0.0};
  double applied_{0.0};
  double previous_command_{0.0};
  Position previous_front_{Position::Zero()};
  Position previous_back_{Position::Zero()};
  double previous_station_{0.0};
  double previous_length_{0.0};
  bool has_projection_{false};
  bool dynamic_active_{false};
  bool nonlinear_active_{false};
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
