#pragma once

#include <array>
#include <limits>
#include <optional>

namespace rotors {

using Vector3 = std::array<double, 3>;

enum class MotorMode { Velocity, Position, Force };
enum class TurningDirection { Clockwise = -1, CounterClockwise = 1 };

struct PositionPidParameters {
  double p = 0.0;
  double i = 0.0;
  double d = 0.0;
  double integral_min = 0.0;
  double integral_max = 0.0;
  double command_min = 0.0;
  double command_max = 0.0;
};

struct MotorParameters {
  MotorMode mode = MotorMode::Velocity;
  TurningDirection turning_direction = TurningDirection::Clockwise;
  double max_rot_velocity_rad_s = 838.0;
  double max_joint_effort_nm = std::numeric_limits<double>::max();
  double motor_constant = 8.54858e-6;     // N / (rad/s)^2
  double moment_constant = 0.016;         // N*m / N
  double time_constant_up_s = 1.0 / 80.0;
  double time_constant_down_s = 1.0 / 40.0;
  double rotor_drag_coefficient = 1.0e-4;
  double rolling_moment_coefficient = 1.0e-6;
  double rotor_velocity_slowdown_sim = 10.0;
  PositionPidParameters position_pid;
};

struct MotorSample {
  double joint_velocity_rad_s = 0.0;  // Signed, in simulation units.
  double joint_position_rad = 0.0;
  Vector3 joint_axis_world{0.0, 0.0, 1.0};   // Unit vector.
  Vector3 rotor_velocity_world_m_s{};        // Linear velocity of the rotor link.
  Vector3 wind_velocity_world_m_s{};
};

struct MotorOutput {
  double actual_rotor_velocity_rad_s = 0.0;  // Before applying this step's command.
  double thrust_n = 0.0;                     // Signed, along rotor local +Z.
  double reaction_torque_nm = 0.0;            // Signed, along rotor local +Z, on parent.
  Vector3 air_drag_force_world_n{};          // On rotor.
  Vector3 rolling_moment_world_nm{};         // On parent.
  std::optional<double> joint_velocity_command_rad_s;
  std::optional<double> joint_effort_command_nm;
  bool rotor_aliasing = false;
};

// One instance per motor. A simulator provides the current joint measurement
// and applies the returned load and joint command in that order.
class MotorModel {
 public:
  explicit MotorModel(MotorParameters parameters = {});

  // Command units: rad/s in Velocity mode, rad in Position mode, N*m in Force mode.
  MotorOutput step(double command, const MotorSample& sample, double dt_s);

  void reset() noexcept;

 private:
  double position_effort(double command, double joint_position, double dt_s);

  MotorParameters parameters_;
  double filter_state_rad_s_ = 0.0;
  double previous_position_error_ = 0.0;
  double position_error_integral_ = 0.0;
};

}  // namespace rotors
