#include "fr_traction/traction_controller_core.hpp"

#include <cmath>
#include <algorithm>

namespace fr_traction
{

namespace
{

PositionControlConfig constant_force_config(
  PositionControlConfig config, double force_deadband_n, double maximum_speed_mps)
{
  // Position traction has its own completion tolerance. Constant-force mode
  // must retain the force-loop deadband and speed ceiling configured for
  // continuous regulation.
  config.tolerance_n = force_deadband_n;
  config.maximum_speed_mps = maximum_speed_mps;
  return config;
}

}  // namespace

TractionControllerCore::TractionControllerCore(
  double virtual_mass,
  double virtual_damping,
  double deadband_n,
  double max_speed_mps,
  double max_acceleration_mps2,
  double integral_gain_s_inv,
  double integral_limit_n,
  double drag_start_force_n,
  double drag_release_force_n,
  double drag_release_confirm_s,
  double drag_gain_mps_per_n,
  double drag_max_speed_mps,
  double smoothing_max_acceleration_mps2,
  double smoothing_max_jerk_mps3,
  double drag_sign_x,
  double drag_sign_y,
  double drag_sign_z,
  const PositionControlConfig & position_config,
  double drag_max_acceleration_mps2,
  double drag_max_jerk_mps3)
: admittance_(
    virtual_mass, virtual_damping, deadband_n, max_speed_mps, max_acceleration_mps2,
    integral_gain_s_inv, integral_limit_n),
  position_controller_(position_config),
  continuous_force_controller_(
    constant_force_config(position_config, deadband_n, max_speed_mps)),
  drag_start_force_n_(drag_start_force_n),
  drag_release_force_n_(drag_release_force_n),
  drag_release_confirm_s_(drag_release_confirm_s),
  drag_gain_mps_per_n_(drag_gain_mps_per_n),
  drag_max_speed_mps_(drag_max_speed_mps),
  drag_sign_x_(drag_sign_x),
  drag_sign_y_(drag_sign_y),
  drag_sign_z_(drag_sign_z),
  smoothing_max_acceleration_mps2_(smoothing_max_acceleration_mps2),
  smoothing_max_jerk_mps3_(smoothing_max_jerk_mps3),
  drag_max_acceleration_mps2_(drag_max_acceleration_mps2),
  drag_max_jerk_mps3_(drag_max_jerk_mps3),
  unloading_max_speed_mps_(std::min(max_speed_mps, 0.020))
{
  if (!std::isfinite(unloading_max_speed_mps_) || unloading_max_speed_mps_ <= 0.0) {
    unloading_max_speed_mps_ = 0.020;
  }
  if (!std::isfinite(drag_start_force_n_) || drag_start_force_n_ <= 0.0) {
    drag_start_force_n_ = 1.0;
  }
  if (!std::isfinite(drag_release_force_n_) || drag_release_force_n_ < 0.0 ||
    drag_release_force_n_ >= drag_start_force_n_)
  {
    drag_release_force_n_ = 0.6;
  }
  if (!std::isfinite(drag_release_confirm_s_) || drag_release_confirm_s_ <= 0.0) {
    drag_release_confirm_s_ = 0.15;
  }
  if (!std::isfinite(drag_gain_mps_per_n_) || drag_gain_mps_per_n_ <= 0.0) {
    drag_gain_mps_per_n_ = 0.00625;
  }
  if (!std::isfinite(drag_max_speed_mps_) || drag_max_speed_mps_ <= 0.0) {
    drag_max_speed_mps_ = 0.050;
  }
  if (!std::isfinite(drag_sign_x_) || std::abs(std::abs(drag_sign_x_) - 1.0) > 1e-9) {
    drag_sign_x_ = -1.0;
  }
  if (!std::isfinite(drag_sign_y_) || std::abs(std::abs(drag_sign_y_) - 1.0) > 1e-9) {
    drag_sign_y_ = -1.0;
  }
  if (!std::isfinite(drag_sign_z_) || std::abs(std::abs(drag_sign_z_) - 1.0) > 1e-9) {
    drag_sign_z_ = 1.0;
  }
  if (!std::isfinite(smoothing_max_acceleration_mps2_) ||
    smoothing_max_acceleration_mps2_ <= 0.0)
  {
    smoothing_max_acceleration_mps2_ = 0.30;
  }
  if (!std::isfinite(smoothing_max_jerk_mps3_) || smoothing_max_jerk_mps3_ <= 0.0) {
    smoothing_max_jerk_mps3_ = 3.0;
  }
  if (!std::isfinite(drag_max_acceleration_mps2_) || drag_max_acceleration_mps2_ <= 0.0) {
    drag_max_acceleration_mps2_ = 0.60;
  }
  if (!std::isfinite(drag_max_jerk_mps3_) || drag_max_jerk_mps3_ <= 0.0) {
    drag_max_jerk_mps3_ = 12.0;
  }
}

void TractionControllerCore::reset()
{
  admittance_.reset();
  position_controller_.reset();
  continuous_force_controller_.reset();
  drag_active_ = false;
  drag_release_elapsed_s_ = 0.0;
  smoothed_velocity_ = {};
  smoothed_acceleration_ = {};
  previous_mode_ = ControlMode::DISABLED;
}

Vec3 TractionControllerCore::smooth_velocity(
  const Vec3 & desired_velocity, double dt_s, bool snap_to_target,
  double maximum_acceleration_mps2, double maximum_jerk_mps3)
{
  if (!finite(desired_velocity) || !std::isfinite(dt_s) || dt_s <= 0.0) {return {};}
  const double acceleration_limit = maximum_acceleration_mps2 > 0.0 ?
    maximum_acceleration_mps2 : smoothing_max_acceleration_mps2_;
  const double jerk_limit = maximum_jerk_mps3 > 0.0 ?
    maximum_jerk_mps3 : smoothing_max_jerk_mps3_;
  const Vec3 previous_velocity = smoothed_velocity_;
  Vec3 desired_acceleration = (desired_velocity - smoothed_velocity_) * (1.0 / dt_s);
  const double requested_acceleration = norm(desired_acceleration);
  if (requested_acceleration > acceleration_limit) {
    desired_acceleration = desired_acceleration *
      (acceleration_limit / requested_acceleration);
  }
  Vec3 acceleration_delta = desired_acceleration - smoothed_acceleration_;
  const double requested_jerk_step = norm(acceleration_delta);
  const double maximum_jerk_step = jerk_limit * dt_s;
  if (requested_jerk_step > maximum_jerk_step) {
    acceleration_delta = acceleration_delta * (maximum_jerk_step / requested_jerk_step);
  }
  smoothed_acceleration_ = smoothed_acceleration_ + acceleration_delta;
  smoothed_velocity_ = smoothed_velocity_ + smoothed_acceleration_ * dt_s;

  // Stop exactly at the requested velocity after the limited trajectory
  // reaches it; this also prevents a deceleration step crossing through zero.
  if (snap_to_target &&
    dot(desired_velocity - previous_velocity, desired_velocity - smoothed_velocity_) <= 0.0 &&
    norm(desired_velocity - previous_velocity) > 1e-12)
  {
    smoothed_velocity_ = desired_velocity;
    smoothed_acceleration_ = {};
  }
  return smoothed_velocity_;
}

ControllerOutput TractionControllerCore::update(
  ControlMode mode,
  const Vec3 & direction,
  double target_force_n,
  const Vec3 & wrench,
  double dt_s,
  const Vec3 & lateral_velocity,
  double linear_speed_mps)
{
  ControllerOutput result;
  if (mode != previous_mode_) {
    // A mode handover must not carry a prior pulling velocity into unloading
    // or carry a search trajectory into normal traction.
    reset();
    previous_mode_ = mode;
  }
  if (mode == ControlMode::DISABLED) {
    reset();
    result.valid = true;
    return result;
  }
  if (mode == ControlMode::HOLD_JOG) {
    Vec3 unit;
    if (!normalize(direction, unit) || !finite(wrench) ||
      !std::isfinite(dt_s) || dt_s <= 0.0 || dt_s > 0.25 ||
      !std::isfinite(linear_speed_mps) || linear_speed_mps < 0.0)
    {
      reset();
      return result;
    }
    result.valid = true;
    if (linear_speed_mps == 0.0) {
      reset();
      return result;
    }
    // The manager already signed the direction. The sensed force is not
    // used as a speed or position target after direction acquisition.
    const double speed = std::min(linear_speed_mps, 0.050);
    const Vec3 ramp = smooth_velocity(unit * speed, dt_s, true, 0.080, 1.0);
    result.scalar_velocity_mps = std::clamp(dot(ramp, unit), 0.0, speed);
    result.linear_velocity = unit * result.scalar_velocity_mps;
    return result;
  }
  if (mode == ControlMode::RELEASING) {
    // Direction correction is deliberately lateral-only. Axial force control
    // is reset and resumes after the new rope direction has settled. Preserve
    // the common velocity smoother across cycles so lateral following can
    // accelerate instead of restarting from zero on every 100 Hz update.
    admittance_.reset();
    continuous_force_controller_.reset();
    drag_active_ = false;
    drag_release_elapsed_s_ = 0.0;
    result.linear_velocity = smooth_velocity(lateral_velocity, dt_s);
    result.valid = finite(result.linear_velocity);
    return result;
  }
  if (mode == ControlMode::DRAGGING) {
    if (!finite(wrench) || !std::isfinite(dt_s) || dt_s <= 0.0) {
      reset();
      return result;
    }
    const double force_n = norm(wrench);
    if (!drag_active_ && force_n >= drag_start_force_n_) {
      drag_active_ = true;
      drag_release_elapsed_s_ = 0.0;
    }
    if (drag_active_ && force_n <= drag_release_force_n_) {
      drag_release_elapsed_s_ += dt_s;
      if (drag_release_elapsed_s_ >= drag_release_confirm_s_) {drag_active_ = false;}
    } else {
      drag_release_elapsed_s_ = 0.0;
    }
    Vec3 desired_velocity;
    if (drag_active_ && force_n > 1e-12) {
      const double speed = std::min(
        drag_max_speed_mps_, drag_gain_mps_per_n_ * std::max(0.0, force_n - drag_release_force_n_));
      // The input has already been converted into tool coordinates by the
      // node.  Each tool force component therefore drives only its matching
      // tool axis; signs are independently configurable for physical checks.
      const Vec3 calibrated_drag_direction{
        drag_sign_x_ * wrench.x, drag_sign_y_ * wrench.y, drag_sign_z_ * wrench.z};
      desired_velocity = calibrated_drag_direction * (speed / force_n);
    }
    result.linear_velocity = smooth_velocity(
      desired_velocity, dt_s, true, drag_max_acceleration_mps2_, drag_max_jerk_mps3_);
    result.scalar_velocity_mps = norm(result.linear_velocity);
    result.valid = finite(result.linear_velocity);
    return result;
  }
  if (mode == ControlMode::DIRECTION_SEARCH || mode == ControlMode::UNLOADING) {
    Vec3 unit;
    if (!normalize(direction, unit) || !finite(wrench) ||
      !std::isfinite(dt_s) || dt_s <= 0.0 || dt_s > 0.25 ||
      !std::isfinite(linear_speed_mps) || linear_speed_mps < 0.0)
    {
      reset();
      return result;
    }
    if (mode == ControlMode::DIRECTION_SEARCH) {
      // The manager supplies a bounded minimum-jerk search profile in base
      // coordinates. Its 0.30 m/s ceiling is independent of traction speed.
      result.scalar_velocity_mps = std::min(linear_speed_mps, 0.30);
      result.linear_velocity = unit * result.scalar_velocity_mps;
      result.valid = finite(result.linear_velocity);
      return result;
    }
    const double force_n = norm(wrench);
    if (!std::isfinite(force_n)) {
      reset();
      return result;
    }
    if (!std::isfinite(target_force_n) || target_force_n < 0.0) {
      reset();
      return result;
    }
    if (force_n <= target_force_n) {
      reset();
      result.valid = true;
      return result;
    }
    // Unload only in the opposite sense to POSITIONING's increasing-force
    // direction. Aim below the stop threshold so it remains reachable rather
    // than approaching the threshold asymptotically forever.
    const double speed_limit_mps = linear_speed_mps > 0.0 ?
      std::min(unloading_max_speed_mps_, linear_speed_mps) : unloading_max_speed_mps_;
    const double speed_mps = std::min(
      speed_limit_mps, 0.004 * (force_n - std::max(0.0, target_force_n - 0.5)));
    const Vec3 smoothed = smooth_velocity(unit * -speed_mps, dt_s);
    result.scalar_velocity_mps = std::clamp(
      dot(smoothed, unit), -speed_limit_mps, 0.0);
    result.linear_velocity = unit * result.scalar_velocity_mps;
    result.valid = finite(result.linear_velocity);
    return result;
  }
  Vec3 unit;
  ForceMetrics metrics;
  if (!normalize(direction, unit) || !project_force(wrench, unit, metrics) ||
    !std::isfinite(target_force_n) || target_force_n < 0.0)
  {
    reset();
    return result;
  }
  if (mode == ControlMode::POSITIONING) {
    result.position_control = position_controller_.update(
      target_force_n, norm(wrench), dt_s);
    if (!result.position_control.valid) {
      reset();
      return result;
    }
    result.scalar_velocity_mps = result.position_control.velocity_mps;
    result.linear_velocity = unit * result.scalar_velocity_mps;
    result.valid = finite(result.linear_velocity);
    return result;
  }
  if (mode == ControlMode::TRACTION) {
    // Constant force needs the same prediction and stiffness-aware braking as
    // position traction, but it never latches into POSITION_HOLD. Whenever
    // the measured tension leaves the deadband this independent controller
    // resumes regulation, so moving external loads are still followed.
    result.position_control = continuous_force_controller_.update(
      target_force_n, norm(wrench), dt_s);
    if (!result.position_control.valid) {
      reset();
      return result;
    }
    const Vec3 desired_velocity =
      unit * result.position_control.velocity_mps + lateral_velocity;
    // The predictive controller can change its request sharply when the
    // measured force rate changes. Keep the commanded velocity on the common
    // jerk-limited trajectory instead of snapping to every new request.
    result.linear_velocity = smooth_velocity(desired_velocity, dt_s, false);
    result.scalar_velocity_mps = dot(result.linear_velocity, unit);
    result.valid = finite(result.linear_velocity);
    return result;
  }
  // Once traction has started, the controlled value is the rope's total
  // tension. A direction change must not make a healthy 5 N rope look like a
  // smaller force merely because it is no longer parallel to the first
  // locked direction. PRETENSION keeps the original axial projection because
  // its direction has not yet been confirmed.
  const double measured_force_n = metrics.actual_force_n;
  if (!std::isfinite(measured_force_n)) {
    reset();
    return result;
  }
  const double scalar = admittance_.update(target_force_n, measured_force_n, dt_s);
  result.scalar_velocity_mps = scalar;
  result.linear_velocity = smooth_velocity(unit * scalar + lateral_velocity, dt_s);
  result.scalar_velocity_mps = dot(result.linear_velocity, unit);
  result.valid = finite(result.linear_velocity);
  return result;
}

}  // namespace fr_traction
