#include "rotors_mujoco/adapter.hpp"

#include "config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <iterator>
#include <stdexcept>
#include <string_view>
#include <unordered_set>
#include <utility>

namespace rotors_mujoco {
namespace {

void check_keys(const YAML::Node& node, std::initializer_list<std::string_view> keys) {
  if (!node.IsMap()) {
    throw std::runtime_error("Expected a YAML mapping");
  }
  for (const auto& entry : node) {
    const auto name = entry.first.as<std::string>();
    if (std::find(keys.begin(), keys.end(), name) == keys.end()) {
      throw std::runtime_error("Unknown YAML key: " + name);
    }
  }
}

rotors::MotorParameters read_motor(const YAML::Node& node, rotors::MotorParameters motor) {
  if (!node) {
    return motor;
  }
  using Motor = rotors::MotorParameters;
  const std::pair<std::string_view, double Motor::*> fields[] = {
      {"max_rot_velocity_rad_s", &Motor::max_rot_velocity_rad_s},
      {"motor_constant", &Motor::motor_constant},
      {"moment_constant", &Motor::moment_constant},
      {"time_constant_up_s", &Motor::time_constant_up_s},
      {"time_constant_down_s", &Motor::time_constant_down_s},
      {"rotor_drag_coefficient", &Motor::rotor_drag_coefficient},
      {"rolling_moment_coefficient", &Motor::rolling_moment_coefficient},
      {"rotor_velocity_slowdown_sim", &Motor::rotor_velocity_slowdown_sim},
  };
  if (!node.IsMap()) {
    throw std::runtime_error("Expected a mapping of motor parameters");
  }
  for (const auto& entry : node) {
    const auto name = entry.first.as<std::string>();
    const auto field = std::find_if(std::begin(fields), std::end(fields),
                                    [&](const auto& f) { return f.first == name; });
    if (field == std::end(fields)) {
      throw std::runtime_error("Unknown motor parameter: " + name);
    }
    motor.*field->second = entry.second.as<double>();
  }
  return motor;
}

void read_joint_actuators(const YAML::Node& entries, const char* group, rotors::MotorMode mode,
                          std::vector<JointActuatorConfig>& actuators) {
  if (!entries) return;
  if (!entries.IsSequence()) {
    throw std::runtime_error(std::string(group) + " must be a sequence");
  }

  for (const auto& entry : entries) {
    if (mode == rotors::MotorMode::Position) {
      check_keys(entry, {"joint", "actuator", "kp", "ki", "kd", "max_torque_nm",
                         "integral_limit_nm"});
    } else {
      check_keys(entry, {"joint", "actuator", "max_torque_nm"});
    }

    JointActuatorConfig config;
    config.joint = entry["joint"].as<std::string>();
    config.actuator = entry["actuator"].as<std::string>(config.joint);
    config.motor.mode = mode;
    config.motor.max_joint_effort_nm = entry["max_torque_nm"].as<double>();
    if (mode == rotors::MotorMode::Position) {
      auto& pid = config.motor.position_pid;
      pid.p = entry["kp"].as<double>();
      pid.i = entry["ki"].as<double>(0.0);
      pid.d = entry["kd"].as<double>(0.0);
      pid.integral_max = entry["integral_limit_nm"].as<double>(0.0);
      pid.integral_min = -pid.integral_max;
    }
    actuators.push_back(std::move(config));
  }
}

void read_frames(const YAML::Node& entries, std::vector<FrameConfig>& frames) {
  if (!entries) return;
  if (!entries.IsSequence()) {
    throw std::runtime_error("frames must be a sequence");
  }
  for (const auto& entry : entries) {
    check_keys(entry, {"ROS_name", "name", "site", "reference"});
    const auto configured_name = entry["ROS_name"];
    const auto legacy_name = entry["name"];
    if (configured_name && legacy_name) {
      throw std::runtime_error("Use either ROS_name or name for each frames entry");
    }
    const auto ros_name = configured_name ? configured_name : legacy_name;
    const auto site = entry["site"];
    if (!ros_name || !ros_name.IsScalar() || !site || !site.IsScalar()) {
      throw std::runtime_error("Each frames entry needs a ROS_name and a site");
    }
    FrameConfig frame;
    frame.name = ros_name.as<std::string>();
    frame.site = site.as<std::string>();
    // Accept the explicit world reference used in existing configs.
    if (const auto reference = entry["reference"]; reference &&
        reference.as<std::string>() != "world") {
      throw std::runtime_error(frame.name + ": frames only support the world reference");
    }
    frames.push_back(std::move(frame));
  }
}

std::array<double, 3> read_vec3(const YAML::Node& node, const char* label) {
  if (!node.IsSequence() || node.size() != 3) {
    throw std::runtime_error(std::string(label) + " must be a 3-element sequence");
  }
  std::array<double, 3> values{};
  for (std::size_t i = 0; i < 3; ++i) {
    values[i] = node[i].as<double>();
    if (!std::isfinite(values[i])) {
      throw std::runtime_error(std::string(label) + " must contain finite numbers");
    }
  }
  return values;
}

}  // namespace

void detail::validate_config(const VehicleConfig& config) {
  if (config.scene.empty() || config.body.empty() || config.rotors.empty()) {
    throw std::runtime_error("A scene, vehicle site (body), and at least one rotor are required");
  }

  constexpr auto topic_characters = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_";
  std::unordered_set<std::string> frame_names;
  for (const auto& frame : config.frames) {
    if (frame.name.empty() || frame.name.find_first_not_of(topic_characters) != std::string::npos) {
      throw std::runtime_error("Frame name must contain only letters, digits or underscores: " + frame.name);
    }
    if (frame.site.empty()) {
      throw std::runtime_error(frame.name + ": frame site must not be empty");
    }
    if (!frame_names.insert(frame.name).second) {
      throw std::runtime_error("Frame name configured more than once: " + frame.name);
    }
  }

  std::unordered_set<std::string> joints, actuators;
  const auto register_channel = [&](const std::string& joint, const std::string& actuator) {
    if (joint.empty() || actuator.empty()) {
      throw std::runtime_error("A configured joint and actuator must both have names");
    }
    if (!joints.insert(joint).second) {
      throw std::runtime_error("Joint configured more than once: " + joint);
    }
    if (!actuators.insert(actuator).second) {
      throw std::runtime_error("Actuator configured more than once: " + actuator);
    }
  };

  for (const auto& rotor : config.rotors) {
    register_channel(rotor.joint, rotor.actuator);
    if ((rotor.axis_sign != -1 && rotor.axis_sign != 1) ||
        !std::isfinite(rotor.velocity_gain) || rotor.velocity_gain <= 0) {
      throw std::runtime_error(rotor.joint + ": axis_sign must be ±1 and velocity_gain positive");
    }
    if (rotor.motor.mode != rotors::MotorMode::Velocity ||
        (rotor.motor.turning_direction != rotors::TurningDirection::Clockwise &&
         rotor.motor.turning_direction != rotors::TurningDirection::CounterClockwise)) {
      throw std::runtime_error(rotor.joint + ": expected a velocity motor and a valid spin direction");
    }
    const auto& p = rotor.motor;
    for (double positive : {p.max_rot_velocity_rad_s, p.time_constant_up_s,
                            p.time_constant_down_s, p.rotor_velocity_slowdown_sim}) {
      if (!std::isfinite(positive) || positive <= 0) {
        throw std::runtime_error(rotor.joint + ": invalid speed limit, time constant or slowdown");
      }
    }
    for (double coefficient : {p.motor_constant, p.moment_constant, p.rotor_drag_coefficient,
                               p.rolling_moment_coefficient}) {
      if (!std::isfinite(coefficient) || coefficient < 0) {
        throw std::runtime_error(rotor.joint + ": load coefficients must be nonnegative and finite");
      }
    }
  }

  for (const auto& actuator : config.joint_actuators) {
    register_channel(actuator.joint, actuator.actuator);
    const auto& motor = actuator.motor;
    if (!std::isfinite(motor.max_joint_effort_nm) || motor.max_joint_effort_nm <= 0) {
      throw std::runtime_error(actuator.joint + ": max_torque_nm must be positive and finite");
    }
    if (motor.mode == rotors::MotorMode::Force) continue;
    if (motor.mode != rotors::MotorMode::Position) {
      throw std::runtime_error(actuator.joint + ": expected position or torque control");
    }
    const auto& pid = motor.position_pid;
    for (double gain : {pid.p, pid.i, pid.d}) {
      if (!std::isfinite(gain) || gain < 0) {
        throw std::runtime_error(actuator.joint + ": PID gains must be nonnegative and finite");
      }
    }
    if (!std::isfinite(pid.integral_min) || !std::isfinite(pid.integral_max) ||
        pid.integral_min > 0 || pid.integral_max < 0 ||
        (pid.i > 0 && (pid.integral_min == 0 || pid.integral_max == 0))) {
      throw std::runtime_error(actuator.joint + ": integral_limit_nm must be finite and nonnegative, "
                               "and positive when ki is enabled");
    }
  }
  for (double value : config.world_scene.pos) {
    if (!std::isfinite(value)) {
      throw std::runtime_error("world_scene.pos must contain finite numbers");
    }
  }
  for (double value : config.world_scene.rpy_deg) {
    if (!std::isfinite(value)) {
      throw std::runtime_error("world_scene.rpy_deg must contain finite numbers");
    }
  }
}

VehicleConfig read_config(const std::filesystem::path& path) {
  auto model_path = path;
  try {
    VehicleConfig config;
    auto root = YAML::LoadFile(path.string());
    if (root.IsMap() && std::as_const(root)["model_config"]) {
      check_keys(root, {"model_config", "viewer", "ros_topics", "publish_rate", "imu_publish_rate", "world_scene"});
      const auto selected = std::as_const(root)["model_config"];
      if (!selected.IsScalar() || selected.Scalar().empty()) {
        throw std::runtime_error("model_config must be a nonempty path to a vehicle YAML file");
      }
      if (const auto viewer = std::as_const(root)["viewer"]) {
        config.viewer = viewer.as<bool>();
      }
      if (const auto rate = std::as_const(root)["publish_rate"]) {
        config.publish_rate = rate.as<double>();
      }
      if (const auto rate = std::as_const(root)["imu_publish_rate"]) {
        config.imu_publish_rate = rate.as<double>();
      }
      if (const auto topics = std::as_const(root)["ros_topics"]; topics && !topics.IsNull()) {
        check_keys(topics, {"actuator_cmd"});
        if (const auto topic = topics["actuator_cmd"]; topic && !topic.IsNull()) {
          if (!topic.IsScalar()) {
            throw std::runtime_error("ros_topics.actuator_cmd must be a topic name");
          }
          const auto& name = topic.Scalar();
          if (name.find_first_not_of(" \t\r\n") != std::string::npos) {
            config.actuator_cmd_topic = name;
          }
        }
      }
      if (const auto ws = std::as_const(root)["world_scene"]; ws && !ws.IsNull()) {
        check_keys(ws, {"path", "pos", "rpy_deg"});
        if (const auto ws_path = ws["path"]; ws_path && !ws_path.IsNull()) {
          if (!ws_path.IsScalar()) {
            throw std::runtime_error("world_scene.path must be a file path");
          }
          const auto& raw = ws_path.Scalar();
          if (raw.find_first_not_of(" \t\r\n") != std::string::npos) {
            config.world_scene.path =
                (std::filesystem::absolute(path).parent_path() / raw).lexically_normal();
          }
        }
        if (const auto pos = ws["pos"]; pos && !pos.IsNull()) {
          config.world_scene.pos = read_vec3(pos, "world_scene.pos");
        }
        if (const auto rpy = ws["rpy_deg"]; rpy && !rpy.IsNull()) {
          config.world_scene.rpy_deg = read_vec3(rpy, "world_scene.rpy_deg");
        }
      }
      model_path = (std::filesystem::absolute(path).parent_path() / selected.Scalar()).lexically_normal();
      root.reset(YAML::LoadFile(model_path.string()));
    }

    check_keys(root, {"scene", "body", "frames", "velocity_gain", "motor_defaults", "rotors", "P_pid", "T_ctrl"});
    const auto scene = root["scene"].as<std::string>();
    if (scene.empty()) {
      throw std::runtime_error("scene must not be empty");
    }
    config.scene = (std::filesystem::absolute(model_path).parent_path() / scene).lexically_normal();
    config.body = root["body"].as<std::string>();
    read_frames(root["frames"], config.frames);
    const double velocity_gain = root["velocity_gain"].as<double>(1.0);
    const auto defaults = read_motor(root["motor_defaults"], {});
    const auto rotor_entries = root["rotors"];
    if (!rotor_entries.IsSequence() || rotor_entries.size() == 0) {
      throw std::runtime_error("rotors must be a nonempty sequence");
    }

    for (const auto& entry : rotor_entries) {
      check_keys(entry, {"joint", "actuator", "force_site", "axis_sign", "spin",
                         "velocity_gain", "motor"});
      RotorConfig rotor;
      rotor.joint = entry["joint"].as<std::string>();
      rotor.actuator = entry["actuator"].as<std::string>(rotor.joint);
      rotor.force_site = entry["force_site"].as<std::string>("");
      rotor.axis_sign = entry["axis_sign"].as<int>(1);
      rotor.velocity_gain = entry["velocity_gain"].as<double>(velocity_gain);
      rotor.motor = read_motor(entry["motor"], defaults);
      const auto spin = entry["spin"].as<std::string>();
      if (spin == "CW") {
        rotor.motor.turning_direction = rotors::TurningDirection::Clockwise;
      } else if (spin == "CCW") {
        rotor.motor.turning_direction = rotors::TurningDirection::CounterClockwise;
      } else {
        throw std::runtime_error(rotor.joint + ": spin must be CW or CCW");
      }
      config.rotors.push_back(std::move(rotor));
    }
    read_joint_actuators(root["P_pid"], "P_pid", rotors::MotorMode::Position, config.joint_actuators);
    read_joint_actuators(root["T_ctrl"], "T_ctrl", rotors::MotorMode::Force, config.joint_actuators);
    detail::validate_config(config);
    return config;
  } catch (const std::exception& e) {
    throw std::runtime_error(model_path.string() + ": " + e.what());
  }
}

VehicleConfig read_config() {
  return read_config(ROTORS_MUJOCO_DEFAULT_CONFIG);
}

}  // namespace rotors_mujoco
