#pragma once

#include <mujoco/mujoco.h>

#include "rotors/motor_model.hpp"

#include <array>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace rotors_mujoco {

struct RotorConfig {
  std::string joint;
  std::string actuator;  // Defaults to the joint name in YAML.
  std::string force_site; // Empty uses the hinge anchor.
  int axis_sign = 1;
  double velocity_gain = 1.0;
  rotors::MotorParameters motor;
};

struct JointActuatorConfig {
  std::string joint;
  std::string actuator;  // Defaults to the joint name in YAML.
  rotors::MotorParameters motor;  // Position or Force, with a joint effort limit.
};

struct FrameConfig {
  std::string name;  // Topic segment under frames/.
  std::string site;
};

struct WorldSceneConfig {
  std::filesystem::path path;                   // Empty means no external environment scene.
  std::array<double, 3> pos{0.0, 0.0, 0.0};     // World ENU position (m).
  std::array<double, 3> rpy_deg{0.0, 0.0, 0.0}; // World ZYX Euler angles (roll, pitch, yaw) in deg.
};

struct VehicleConfig {
  std::filesystem::path scene;
  std::string body;  // MJCF site defining the vehicle frame.
  std::vector<RotorConfig> rotors;  // Input channel order.
  std::vector<JointActuatorConfig> joint_actuators;
  bool viewer = false;  // Set by the top-level model selector.
  std::vector<FrameConfig> frames;
  WorldSceneConfig world_scene;
  std::string actuator_cmd_topic = "/robot_sim/actuator_cmd";
  double publish_rate = 100.0;
  double imu_publish_rate = 400.0;
};

// A path can point to a vehicle YAML or to a YAML that selects it through model_config.
VehicleConfig read_config(const std::filesystem::path& path);
VehicleConfig read_config();  // Loads the project model.yaml.

enum class ModelMode { Full, RotorBench, FullWithImu };
inline constexpr char kBodyAccelerometerName[] = "rotors_mujoco_body_accel";
inline constexpr char kWorldScenePrefix[] = "env_";
using ModelPtr = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;

// Configures rotor velocity servos and, in both full modes, joint torque actuators.
// FullWithImu attaches an accelerometer to the configured vehicle site.
ModelPtr load_model(const VehicleConfig& config, ModelMode mode = ModelMode::Full);

struct RotorBinding {
  int joint_id;
  int actuator_id;
  int velocity_dof;
  int rotor_body_id;
  int parent_body_id;
  int force_site_id;  // -1 selects the joint anchor.
  int axis_sign;
};

struct RotorTelemetry {
  rotors::MotorOutput motor;
  rotors::Vector3 force_world_n{};
  rotors::Vector3 torque_world_nm{};
};

// Each simulation has one adapter and its own motor states; model and data
// must outlive the adapter. Use the model returned by load_model.
class MujocoRotors {
 public:
  MujocoRotors(const mjModel& model, mjData& data, const VehicleConfig& config);

  // Call once between mj_step1 and mj_step2. Writes the rotor controls and
  // returns only this step's rotor forces for the caller to sum into qfrc_applied.
  const std::vector<mjtNum>& apply(const std::vector<double>& target_rad_s,
                                   const rotors::Vector3& wind_world_m_s = {});

  // Call alongside mj_resetData when restarting an episode.
  void reset();

  const std::vector<RotorBinding>& bindings() const noexcept { return bindings_; }
  const std::vector<RotorTelemetry>& telemetry() const noexcept { return telemetry_; }

 private:
  const mjModel& model_;
  mjData& data_;
  std::vector<RotorBinding> bindings_;
  std::vector<rotors::MotorModel> motors_;
  std::vector<RotorTelemetry> telemetry_;
  std::vector<mjtNum> forces_;
};

// Model and data must outlive the adapter. Use a model loaded in Full mode.
class MujocoJointActuators {
 public:
  MujocoJointActuators(const mjModel& model, mjData& data, const VehicleConfig& config);

  // Call once between mj_step1 and mj_step2. Each vector follows its YAML list order.
  // An unused mode takes an empty vector.
  void apply(const std::vector<double>& target_positions_rad,
             const std::vector<double>& target_torques_nm);

  // Call alongside mj_resetData when restarting an episode.
  void reset() noexcept;

 private:
  struct Channel {
    int actuator_id;
    int position_address;
    double max_torque_nm;
    rotors::MotorModel motor;
  };

  const mjModel& model_;
  mjData& data_;
  std::vector<Channel> position_channels_;
  std::vector<Channel> torque_channels_;
};

}  // namespace rotors_mujoco
