#include "rotors_mujoco/adapter.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace {

using rotors_mujoco::VehicleConfig;

struct Command {
  double time_s;
  std::vector<double> targets;
};

double number(const std::string& text) {
  std::size_t end = 0;
  const double value = std::stod(text, &end);
  if (!std::isfinite(value) || end != text.size()) {
    throw std::runtime_error("Expected a finite number: " + text);
  }
  return value;
}

std::vector<std::string> csv_fields(std::string_view row) {
  std::vector<std::string> fields;
  for (;;) {
    const auto comma = row.find(',');
    auto field = row.substr(0, comma);
    const auto begin = field.find_first_not_of(" \t\r");
    if (begin != std::string_view::npos) {
      field = field.substr(begin, field.find_last_not_of(" \t\r") - begin + 1);
    } else {
      field = {};
    }
    fields.emplace_back(field);
    if (comma == std::string_view::npos) return fields;
    row.remove_prefix(comma + 1);
  }
}

std::vector<Command> read_commands(const VehicleConfig& config, const std::string& path) {
  std::ifstream input(path);
  std::string line;
  if (!std::getline(input, line)) {
    throw std::runtime_error("Could not read replay CSV: " + path);
  }
  std::vector<std::string> expected{"time_s"};
  for (const auto& rotor : config.rotors) expected.push_back(rotor.joint);
  if (csv_fields(line) != expected) {
    throw std::runtime_error("Replay CSV header must be time_s followed by the configured joint names in order");
  }

  std::vector<Command> commands;
  for (std::size_t row = 2; std::getline(input, line); ++row) {
    if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
    try {
      const auto fields = csv_fields(line);
      if (fields.size() != expected.size()) {
        throw std::runtime_error("Wrong number of speed columns");
      }
      Command command{number(fields[0]), {}};
      if (commands.empty() ? command.time_s != 0 : command.time_s <= commands.back().time_s) {
        throw std::runtime_error("Replay times must start at zero and increase strictly");
      }
      for (std::size_t i = 1; i < fields.size(); ++i) command.targets.push_back(number(fields[i]));
      commands.push_back(std::move(command));
    } catch (const std::exception& e) {
      throw std::runtime_error(path + ":" + std::to_string(row) + ": " + e.what());
    }
  }
  if (commands.empty()) throw std::runtime_error("Replay CSV has no commands: " + path);
  if (input.bad()) throw std::runtime_error("Failed while reading replay CSV: " + path);
  return commands;
}

void print_bindings(const mjModel& m, const mjData& d, const VehicleConfig& config,
                    const rotors_mujoco::MujocoRotors& adapter) {
  std::cout << "MuJoCo " << mj_versionString() << "\nscene: " << config.scene.string()
            << "\nvehicle site: " << config.body << "\nrotors: " << config.rotors.size()
            << ", total actuators: " << m.nu << ", equality constraints: " << m.neq << '\n';
  for (std::size_t i = 0; i < config.rotors.size(); ++i) {
    const auto& b = adapter.bindings()[i];
    const auto& rotor = config.rotors[i];
    const auto* axis = d.xaxis + 3 * b.joint_id;
    const auto* point = b.force_site_id < 0 ? d.xanchor + 3 * b.joint_id
                                           : d.site_xpos + 3 * b.force_site_id;
    std::cout << i << "  " << rotor.joint
              << "  actuator=" << rotor.actuator << "[" << b.actuator_id << "]"
              << "  rotor=" << mj_id2name(&m, mjOBJ_BODY, b.rotor_body_id)
              << "  parent=" << mj_id2name(&m, mjOBJ_BODY, b.parent_body_id)
              << "  point_m=(" << point[0] << "," << point[1] << "," << point[2] << ")"
              << "  axis=(" << b.axis_sign * axis[0] << "," << b.axis_sign * axis[1]
              << "," << b.axis_sign * axis[2] << ")"
              << "  spin=" << (rotor.motor.turning_direction == rotors::TurningDirection::Clockwise
                                   ? "CW" : "CCW") << '\n';
  }
}

void run_bench(const mjModel& m, mjData& d, const VehicleConfig& config,
               rotors_mujoco::MujocoRotors& adapter, const std::vector<Command>& commands,
               double duration_s) {
  std::cout << "time_s,joint,target_rad_s,actual_signed_rad_s,hinge_command_rad_s,"
               "thrust_n,reaction_torque_nm,force_x_n,force_y_n,force_z_n,"
               "torque_x_nm,torque_y_nm,torque_z_nm\n"
            << std::setprecision(10);
  std::size_t index = 0;
  while (d.time < duration_s - 1e-12) {
    const double time = d.time;
    mj_step1(&m, &d);
    if (d.time != time) {
      throw std::runtime_error("MuJoCo reset while preparing step at " + std::to_string(time) + " s");
    }
    while (index + 1 < commands.size() && commands[index + 1].time_s <= time + 1e-12) ++index;
    const auto& targets = commands[index].targets;
    const auto& load = adapter.apply(targets);
    mju_copy(d.qfrc_applied, load.data(), m.nv);

    for (std::size_t i = 0; i < config.rotors.size(); ++i) {
      const auto& t = adapter.telemetry()[i];
      const auto actuator = adapter.bindings()[i].actuator_id;
      std::cout << time << ',' << config.rotors[i].joint << ',' << targets[i]
                << ',' << t.motor.actual_rotor_velocity_rad_s << ',' << d.ctrl[actuator]
                << ',' << t.motor.thrust_n << ',' << t.motor.reaction_torque_nm;
      for (auto v : t.force_world_n) std::cout << ',' << v;
      for (auto v : t.torque_world_nm) std::cout << ',' << v;
      std::cout << '\n';
    }
    mj_step2(&m, &d);
    if (!(d.time > time) || d.warning[mjWARN_BADQPOS].number ||
        d.warning[mjWARN_BADQVEL].number || d.warning[mjWARN_BADQACC].number ||
        d.warning[mjWARN_BADCTRL].number) {
      throw std::runtime_error("MuJoCo failed to advance cleanly at " + std::to_string(time) + " s");
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  const std::string mode = argc > 1 ? argv[1] : "";
  const bool check = mode == "check";
  const bool step = mode == "step";
  const bool replay = mode == "replay";
  const int command_args = step ? 3 : replay ? 1 : 0;
  const bool explicit_config = argc == command_args + 3;
  if ((!check && !step && !replay) || (!explicit_config && argc != command_args + 2)) {
    std::cerr << "Usage:\n"
                 "  rotors_test check [CONFIG.yaml]\n"
                 "  rotors_test step [CONFIG.yaml] JOINT TARGET_RAD_S DURATION_S\n"
                 "  rotors_test replay [CONFIG.yaml] COMMANDS.csv\n";
    return 2;
  }
  try {
    const auto config = explicit_config ? rotors_mujoco::read_config(argv[2])
                                        : rotors_mujoco::read_config();
    const auto args = argv + (explicit_config ? 3 : 2);
    const auto model_mode = check ? rotors_mujoco::ModelMode::Full : rotors_mujoco::ModelMode::RotorBench;
    const auto model = rotors_mujoco::load_model(config, model_mode);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    if (!data) throw std::runtime_error("Could not allocate MuJoCo simulation data");
    rotors_mujoco::MujocoRotors adapter(*model, *data, config);
    if (check) {
      mj_step1(model.get(), data.get());
      print_bindings(*model, *data, config, adapter);
    } else if (step) {
      const auto joint = std::find_if(config.rotors.begin(), config.rotors.end(),
                                     [&](const auto& rotor) { return rotor.joint == args[0]; });
      if (joint == config.rotors.end()) throw std::runtime_error(std::string("Unknown joint: ") + args[0]);
      const double duration = number(args[2]);
      if (duration < model->opt.timestep) {
        throw std::runtime_error("Step duration must cover at least one MuJoCo time step");
      }
      Command command{0, std::vector<double>(config.rotors.size())};
      command.targets[std::distance(config.rotors.begin(), joint)] = number(args[1]);
      run_bench(*model, *data, config, adapter, {std::move(command)}, duration);
    } else {
      const auto commands = read_commands(config, args[0]);
      const double duration = commands.back().time_s + model->opt.timestep;
      run_bench(*model, *data, config, adapter, commands, duration);
    }
  } catch (const std::exception& e) {
    std::cerr << "rotors_test: " << e.what() << '\n';
    return 1;
  }
}
