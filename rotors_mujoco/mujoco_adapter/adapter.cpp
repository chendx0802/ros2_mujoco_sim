#include "rotors_mujoco/adapter.hpp"

#include "config.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rotors_mujoco {
namespace {

int find_id(const mjModel& model, mjtObj type, const std::string& name) {
  const int id = mj_name2id(&model, type, name.c_str());
  if (id < 0) {
    throw std::runtime_error("Model object not found: " + name);
  }
  return id;
}

bool is_descendant(const mjModel& model, int body, int ancestor) {
  while (body != 0 && body != ancestor) {
    body = model.body_parentid[body];
  }
  return body == ancestor;
}

RotorBinding bind(const mjModel& model, const RotorConfig& config, int vehicle_body) {
  const int joint = find_id(model, mjOBJ_JOINT, config.joint);
  const int actuator = find_id(model, mjOBJ_ACTUATOR, config.actuator);
  if (model.jnt_type[joint] != mjJNT_HINGE || model.jnt_limited[joint]) {
    throw std::runtime_error(config.joint + ": rotor needs a continuous hinge");
  }
  if (model.actuator_trntype[actuator] != mjTRN_JOINT ||
      model.actuator_trnid[2 * actuator] != joint) {
    throw std::runtime_error(config.actuator + ": actuator does not drive " + config.joint);
  }
  const int body = model.jnt_bodyid[joint];
  const int parent = model.body_parentid[body];
  if (!is_descendant(model, parent, vehicle_body)) {
    throw std::runtime_error(config.joint + ": rotor parent is not on the configured vehicle");
  }
  const int site = config.force_site.empty() ? -1 : find_id(model, mjOBJ_SITE, config.force_site);
  if (site >= 0 && model.site_bodyid[site] != body) {
    throw std::runtime_error(config.force_site + ": force site must belong to " + config.joint);
  }
  return {joint, actuator, model.jnt_dofadr[joint], body, parent, site, config.axis_sign};
}

}  // namespace

MujocoRotors::MujocoRotors(const mjModel& model, mjData& data, const VehicleConfig& config)
    : model_(model), data_(data), telemetry_(config.rotors.size()), forces_(model.nv) {
  if (model.opt.integrator == mjINT_RK4) {
    throw std::runtime_error("The split MuJoCo step requires an Euler or implicit integrator");
  }
  const int vehicle_site = find_id(model, mjOBJ_SITE, config.body);
  const int vehicle = model.site_bodyid[vehicle_site];
  if (vehicle == 0) {
    throw std::runtime_error("Vehicle site must be attached to a vehicle body: " + config.body);
  }
  for (const auto& rotor : config.rotors) {
    bindings_.push_back(bind(model, rotor, vehicle));
    motors_.emplace_back(rotor.motor);
  }
}

const std::vector<mjtNum>& MujocoRotors::apply(const std::vector<double>& target_rad_s,
                                             const rotors::Vector3& wind_world_m_s) {
  const auto finite = [](double v) { return std::isfinite(v); };
  if (target_rad_s.size() != bindings_.size() ||
      !std::all_of(target_rad_s.begin(), target_rad_s.end(), finite) ||
      !std::all_of(wind_world_m_s.begin(), wind_world_m_s.end(), finite)) {
    throw std::runtime_error("Expected one finite target speed per rotor and a finite world wind");
  }

  std::fill(forces_.begin(), forces_.end(), 0);
  for (std::size_t i = 0; i < bindings_.size(); ++i) {
    const auto& b = bindings_[i];
    const mjtNum* point = b.force_site_id < 0 ? data_.xanchor + 3 * b.joint_id
                                             : data_.site_xpos + 3 * b.force_site_id;
    const mjtNum* com = data_.xipos + 3 * b.rotor_body_id;
    mjtNum body_velocity[6]{}, offset[3]{}, extra_velocity[3]{};
    mj_objectVelocity(&model_, &data_, mjOBJ_BODY, b.rotor_body_id, body_velocity, 0);
    mju_sub3(offset, point, com);
    mju_cross(extra_velocity, body_velocity, offset);

    rotors::MotorSample sample;
    sample.joint_velocity_rad_s = b.axis_sign * data_.qvel[b.velocity_dof];
    sample.wind_velocity_world_m_s = wind_world_m_s;
    for (int k = 0; k < 3; ++k) {
      sample.joint_axis_world[k] = b.axis_sign * data_.xaxis[3 * b.joint_id + k];
      sample.rotor_velocity_world_m_s[k] = body_velocity[3 + k] + extra_velocity[k];
    }

    auto& output = telemetry_[i];
    output.motor = motors_[i].step(target_rad_s[i], sample, model_.opt.timestep);
    for (int k = 0; k < 3; ++k) {
      output.force_world_n[k] = output.motor.thrust_n * sample.joint_axis_world[k] +
                                output.motor.air_drag_force_world_n[k];
      output.torque_world_nm[k] = output.motor.reaction_torque_nm * sample.joint_axis_world[k] +
                                  output.motor.rolling_moment_world_nm[k];
    }
    const mjtNum zero[3]{};
    mj_applyFT(&model_, &data_, output.force_world_n.data(), zero, point,
               b.rotor_body_id, forces_.data());
    mj_applyFT(&model_, &data_, zero, output.torque_world_nm.data(),
               data_.xipos + 3 * b.parent_body_id, b.parent_body_id, forces_.data());
    data_.ctrl[b.actuator_id] = b.axis_sign * output.motor.joint_velocity_command_rad_s.value();
  }
  return forces_;
}

void MujocoRotors::reset() {
  for (auto& motor : motors_) {
    motor.reset();
  }
  std::fill(forces_.begin(), forces_.end(), 0);
  std::fill(telemetry_.begin(), telemetry_.end(), RotorTelemetry{});
}

MujocoJointActuators::MujocoJointActuators(const mjModel& model, mjData& data,
                                         const VehicleConfig& config)
    : model_(model), data_(data) {
  detail::validate_config(config);
  if (!config.joint_actuators.empty() && model.opt.integrator == mjINT_RK4) {
    throw std::runtime_error("The split MuJoCo step requires an Euler or implicit integrator");
  }
  for (const auto& entry : config.joint_actuators) {
    const int joint = find_id(model, mjOBJ_JOINT, entry.joint);
    const int actuator = find_id(model, mjOBJ_ACTUATOR, entry.actuator);
    if (model.jnt_type[joint] != mjJNT_HINGE || model.actuator_trntype[actuator] != mjTRN_JOINT ||
        model.actuator_trnid[2 * actuator] != joint || model.actuator_gear[6 * actuator] != 1 ||
        model.actuator_dyntype[actuator] != mjDYN_NONE ||
        model.actuator_gaintype[actuator] != mjGAIN_FIXED ||
        model.actuator_gainprm[mjNGAIN * actuator] != 1 ||
        model.actuator_biastype[actuator] != mjBIAS_NONE || model.actuator_plugin[actuator] >= 0) {
      throw std::runtime_error(entry.actuator + ": expected a unit-gear torque actuator for " + entry.joint);
    }

    auto motor = entry.motor;
    const double limit = motor.max_joint_effort_nm;
    motor.position_pid.command_min = -limit;
    motor.position_pid.command_max = limit;
    auto& channels = motor.mode == rotors::MotorMode::Position ? position_channels_ : torque_channels_;
    channels.push_back({actuator, model.jnt_qposadr[joint], limit, rotors::MotorModel(motor)});
  }
}

void MujocoJointActuators::apply(const std::vector<double>& target_positions_rad,
                                 const std::vector<double>& target_torques_nm) {
  const auto finite = [](double v) { return std::isfinite(v); };
  if (target_positions_rad.size() != position_channels_.size() ||
      target_torques_nm.size() != torque_channels_.size() ||
      !std::all_of(target_positions_rad.begin(), target_positions_rad.end(), finite) ||
      !std::all_of(target_torques_nm.begin(), target_torques_nm.end(), finite)) {
    throw std::runtime_error("Expected one finite target per P_pid and T_ctrl channel");
  }
  for (const auto& channel : position_channels_) {
    if (!finite(data_.qpos[channel.position_address])) {
      throw std::runtime_error("Position PID requires finite joint angle feedback");
    }
  }

  const auto apply_channels = [&](std::vector<Channel>& channels, const std::vector<double>& targets) {
    for (std::size_t i = 0; i < channels.size(); ++i) {
      auto& channel = channels[i];
      rotors::MotorSample sample;
      sample.joint_position_rad = data_.qpos[channel.position_address];
      const auto output = channel.motor.step(targets[i], sample, model_.opt.timestep);
      data_.ctrl[channel.actuator_id] = std::clamp(output.joint_effort_command_nm.value(),
                                                   -channel.max_torque_nm, channel.max_torque_nm);
    }
  };
  apply_channels(position_channels_, target_positions_rad);
  apply_channels(torque_channels_, target_torques_nm);
}

void MujocoJointActuators::reset() noexcept {
  for (auto& channel : position_channels_) {
    channel.motor.reset();
  }
}

}  // namespace rotors_mujoco
