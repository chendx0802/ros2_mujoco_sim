#include "rotors/motor_model.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {

constexpr double kPi = 3.14159265358979323846;

void require(bool condition, const char* message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

void near(double actual, double expected, const char* label) {
  if (!(std::abs(actual - expected) <= 1e-10)) {
    throw std::runtime_error(std::string(label) + ": " + std::to_string(actual) +
                             " != " + std::to_string(expected));
  }
}

void test_velocity_filter_and_order() {
  rotors::MotorParameters parameters;
  parameters.max_rot_velocity_rad_s = 100.0;
  parameters.motor_constant = 0.01;
  parameters.moment_constant = 0.2;
  parameters.time_constant_up_s = 0.1;
  parameters.time_constant_down_s = 0.2;
  rotors::MotorModel motor(parameters);
  rotors::MotorSample sample;

  auto output = motor.step(150.0, sample, 0.1);
  const double first_command = -6.321205588285577;
  near(output.joint_velocity_command_rad_s.value(), first_command, "CW filtered and capped command");
  near(output.thrust_n, 0.0, "load before first speed update");
  require(!output.joint_effort_command_nm, "velocity mode must issue a velocity command");

  sample.joint_velocity_rad_s = -2.0;
  output = motor.step(0.0, sample, 0.2);
  near(output.actual_rotor_velocity_rad_s, -20.0, "unscaled measured speed");
  near(output.thrust_n, 4.0, "thrust uses measured speed even when it differs from command");
  near(output.reaction_torque_nm, 0.8, "CW reaction torque");
  near(output.joint_velocity_command_rad_s.value(), -2.3254415793482963, "slowdown time constant");

  motor.reset();
  const auto reset_output = motor.step(150.0, {}, 0.1);
  near(reset_output.joint_velocity_command_rad_s.value(), first_command, "reset filter state");
}

void test_reversed_rotor_with_tilted_axis_and_wind() {
  rotors::MotorParameters parameters;
  parameters.turning_direction = rotors::TurningDirection::CounterClockwise;
  parameters.motor_constant = 0.01;
  parameters.moment_constant = 0.2;
  parameters.rotor_drag_coefficient = 0.1;
  parameters.rolling_moment_coefficient = 0.05;
  rotors::MotorModel motor(parameters);
  rotors::MotorSample sample;
  sample.joint_axis_world = {0.6, 0.0, 0.8};
  sample.rotor_velocity_world_m_s = {2.0, 6.0, 8.0};
  sample.wind_velocity_world_m_s = {1.0, 4.0, 5.0};
  sample.joint_velocity_rad_s = -2.0;

  const auto output = motor.step(-50.0, sample, 0.025);
  near(output.thrust_n, -4.0, "negative thrust at reversed speed");
  near(output.reaction_torque_nm, 0.8, "reversed CCW reaction torque");
  near(output.air_drag_force_world_n[0], 1.6, "crossflow drag x");
  near(output.air_drag_force_world_n[1], -4.0, "crossflow drag y");
  near(output.air_drag_force_world_n[2], -1.2, "crossflow drag z");
  near(output.rolling_moment_world_nm[0], 0.8, "rolling moment x");
  near(output.rolling_moment_world_nm[1], -2.0, "rolling moment y");
  near(output.rolling_moment_world_nm[2], -0.6, "rolling moment z");
  near(output.joint_velocity_command_rad_s.value(), -3.1606027941427883, "negative command passes through");

  sample.joint_velocity_rad_s = 400.0;
  require(motor.step(0.0, sample, 0.01).rotor_aliasing, "positive speed above Nyquist");
  sample.joint_velocity_rad_s = -400.0;
  require(!motor.step(0.0, sample, 0.01).rotor_aliasing, "upstream signed aliasing check");
  require(!motor.step(0.0, sample, 0.0).rotor_aliasing, "zero timestep aliasing check");
}

void test_position_pid() {
  rotors::MotorParameters parameters;
  parameters.mode = rotors::MotorMode::Position;
  parameters.position_pid = {2.0, 3.0, 0.5, -0.15, 0.15, -0.8, 0.8};
  rotors::MotorModel motor(parameters);
  rotors::MotorSample sample;
  sample.joint_position_rad = 0.1;
  auto output = motor.step(0.0, sample, 0.1);
  near(output.joint_effort_command_nm.value(), -0.73, "initial PID effort");
  require(!output.joint_velocity_command_rad_s, "position mode must issue an effort command");
  near(motor.step(0.0, sample, 0.0).joint_effort_command_nm.value(), 0.0, "zero timestep PID");
  near(motor.step(0.0, sample, 0.1).joint_effort_command_nm.value(), -0.26, "accumulated integral");

  sample.joint_position_rad = 1.0;
  near(motor.step(0.0, sample, 0.1).joint_effort_command_nm.value(), -0.8, "negative command limit");
  sample.joint_position_rad = 0.0;
  near(motor.step(0.0, sample, 0.1).joint_effort_command_nm.value(), 0.8, "positive command limit");
  near(motor.step(0.0, sample, 0.1).joint_effort_command_nm.value(), -0.15, "integral windup limit");
  motor.reset();
  near(motor.step(0.0, sample, 0.1).joint_effort_command_nm.value(), 0.0, "reset PID state");

  parameters.position_pid = {1.0, 0.0, 0.0, 0.0, 0.0, 1.0, -1.0};
  rotors::MotorModel wrap_motor(parameters);
  sample.joint_position_rad = 2.0 * kPi - 0.1;
  near(wrap_motor.step(0.1, sample, 0.1).joint_effort_command_nm.value(), 0.2, "shortest angle");
  sample.joint_position_rad = kPi;
  near(wrap_motor.step(0.0, sample, 0.1).joint_effort_command_nm.value(), kPi, "pi wraps to minus pi");
  sample.joint_position_rad = std::numeric_limits<double>::infinity();
  near(wrap_motor.step(0.0, sample, 0.1).joint_effort_command_nm.value(), 0.0, "invalid angle");
}

void test_force_limit() {
  rotors::MotorParameters parameters;
  parameters.mode = rotors::MotorMode::Force;
  parameters.max_joint_effort_nm = 3.0;
  rotors::MotorModel motor(parameters);
  const auto output = motor.step(5.0, {}, 0.001);
  near(output.joint_effort_command_nm.value(), 3.0, "positive effort limit");
  near(output.thrust_n, 0.0, "force mode does not generate aerodynamic loads");
  near(motor.step(-5.0, {}, 0.001).joint_effort_command_nm.value(), -5.0, "negative effort passes through");
}

}  // namespace

int main() {
  try {
    test_velocity_filter_and_order();
    test_reversed_rotor_with_tilted_axis_and_wind();
    test_position_pid();
    test_force_limit();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
