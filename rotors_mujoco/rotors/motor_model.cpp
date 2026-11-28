/*
 * Copyright 2015 Fadri Furrer, ASL, ETH Zurich, Switzerland
 * Copyright 2015 Michael Burri, ASL, ETH Zurich, Switzerland
 * Copyright 2015 Mina Kamel, ASL, ETH Zurich, Switzerland
 * Copyright 2015 Janosch Nikolic, ASL, ETH Zurich, Switzerland
 * Copyright 2015 Markus Achtelik, ASL, ETH Zurich, Switzerland
 * Copyright 2016 Geoffrey Hunter <gbmhunter@gmail.com>
 * Copyright (C) 2012 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (see LICENSE).
 * Adapted from ETH RotorS and Gazebo Classic for a standalone C++ library.
 */

#include "rotors/motor_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rotors {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kAngleTolerance = 1e-8;

double normalize_angle(double angle) {
  double wrapped = std::copysign(std::fmod(std::abs(angle), 2.0 * kPi), angle);
  if (std::abs(wrapped - 2.0 * kPi) < kAngleTolerance) {
    wrapped = 0.0;
  }
  if (wrapped < 0.0) {
    wrapped += 2.0 * kPi;
  }
  return wrapped;
}

bool positive_finite(double value) {
  return std::isfinite(value) && value > 0.0;
}

}  // namespace

MotorModel::MotorModel(MotorParameters parameters) : parameters_(parameters) {
  if (parameters_.mode == MotorMode::Velocity &&
      (!positive_finite(parameters_.time_constant_up_s) ||
       !positive_finite(parameters_.time_constant_down_s) ||
       !positive_finite(parameters_.rotor_velocity_slowdown_sim))) {
    throw std::invalid_argument(
        "Rotor time constants and slowdown must be positive and finite");
  }
}

void MotorModel::reset() noexcept {
  filter_state_rad_s_ = 0.0;
  previous_position_error_ = 0.0;
  position_error_integral_ = 0.0;
}

MotorOutput MotorModel::step(double command, const MotorSample& sample, double dt_s) {
  if (!std::isfinite(dt_s) || dt_s < 0.0) {
    throw std::invalid_argument("Rotor time step must be nonnegative and finite");
  }

  MotorOutput output;
  switch (parameters_.mode) {
    case MotorMode::Position:
      output.joint_effort_command_nm = position_effort(command, sample.joint_position_rad, dt_s);
      return output;
    case MotorMode::Force:
      output.joint_effort_command_nm = std::min(command, parameters_.max_joint_effort_nm);
      return output;
    case MotorMode::Velocity:
      break;
  }

  const auto& p = parameters_;
  const int direction = static_cast<int>(p.turning_direction);
  const double omega = sample.joint_velocity_rad_s * p.rotor_velocity_slowdown_sim;
  const int speed_sign = (omega > 0.0) - (omega < 0.0);
  output.actual_rotor_velocity_rad_s = omega;
  output.rotor_aliasing =
      dt_s > 0.0 && sample.joint_velocity_rad_s / (2.0 * kPi) > 1.0 / (2.0 * dt_s);
  output.thrust_n = direction * speed_sign * omega * omega * p.motor_constant;
  output.reaction_torque_nm = -direction * output.thrust_n * p.moment_constant;

  Vector3 relative_velocity{};
  double axial_velocity = 0.0;
  for (std::size_t i = 0; i < relative_velocity.size(); ++i) {
    relative_velocity[i] = sample.rotor_velocity_world_m_s[i] - sample.wind_velocity_world_m_s[i];
    axial_velocity += relative_velocity[i] * sample.joint_axis_world[i];
  }
  const double drag = -std::abs(omega) * p.rotor_drag_coefficient;
  const double rolling = -std::abs(omega) * p.rolling_moment_coefficient;
  for (std::size_t i = 0; i < relative_velocity.size(); ++i) {
    const double perpendicular_velocity =
        relative_velocity[i] - axial_velocity * sample.joint_axis_world[i];
    output.air_drag_force_world_n[i] = drag * perpendicular_velocity;
    output.rolling_moment_world_nm[i] = rolling * perpendicular_velocity;
  }

  // The load above uses the measured joint speed. The filter determines the
  // command issued to the joint after that load has been computed.
  const double target = std::min(command, p.max_rot_velocity_rad_s);
  const double tau = target > filter_state_rad_s_ ? p.time_constant_up_s : p.time_constant_down_s;
  const double alpha = std::exp(-dt_s / tau);
  filter_state_rad_s_ = alpha * filter_state_rad_s_ + (1.0 - alpha) * target;
  output.joint_velocity_command_rad_s =
      direction * filter_state_rad_s_ / p.rotor_velocity_slowdown_sim;
  return output;
}

double MotorModel::position_effort(double command, double joint_position, double dt_s) {
  double error = normalize_angle(joint_position) - normalize_angle(command);
  if (error > kPi) {
    error -= 2.0 * kPi;
  }
  if (error < -kPi) {
    error += 2.0 * kPi;
  }
  if (std::abs(error - kPi) < kAngleTolerance) {
    error = -kPi;
  }
  if (dt_s == 0.0 || !std::isfinite(error)) {
    return 0.0;
  }

  const auto& pid = parameters_.position_pid;
  const double p_term = pid.p * error;
  position_error_integral_ += dt_s * error;
  double i_term = pid.i * position_error_integral_;
  if (i_term > pid.integral_max) {
    i_term = pid.integral_max;
    position_error_integral_ = i_term / pid.i;
  } else if (i_term < pid.integral_min) {
    i_term = pid.integral_min;
    position_error_integral_ = i_term / pid.i;
  }

  const double d_term = pid.d * ((error - previous_position_error_) / dt_s);
  previous_position_error_ = error;
  const double effort = -p_term - i_term - d_term;
  if (pid.command_max >= pid.command_min) {
    return std::clamp(effort, pid.command_min, pid.command_max);
  }
  return effort;
}

}  // namespace rotors
