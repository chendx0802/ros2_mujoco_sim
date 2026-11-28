#include "rotors_mujoco/adapter.hpp"

#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {

constexpr auto kScene = "joint_actuators_fixture.xml";
constexpr auto kConfig = "joint_actuators_fixture.yaml";

void require(bool condition, std::string_view message) {
  if (!condition) throw std::runtime_error(std::string(message));
}

void write_file(const char* path, std::string_view contents) {
  std::ofstream file(path);
  file << contents;
  file.close();
  require(static_cast<bool>(file), "Could not write the test fixture");
}

rotors_mujoco::VehicleConfig read_config(std::string_view joint_actuators) {
  const std::string base = std::string("scene: ") + kScene +
                           "\nbody: vehicle_frame\nrotors:\n  - {joint: rotor, spin: CCW}\n";
  write_file(kConfig, base + std::string(joint_actuators));
  return rotors_mujoco::read_config(kConfig);
}

void rejects_config(std::string_view entries, std::string_view message) {
  try {
    read_config(entries);
  } catch (const std::runtime_error& error) {
    require(std::string_view(error.what()).find(message) != std::string_view::npos,
            error.what());
    return;
  }
  throw std::runtime_error("Invalid configuration was accepted");
}

void test_position() {
  const auto config = read_config(
      "P_pid:\n  - {joint: hinge, actuator: servo, kp: 10, kd: 0.7, max_torque_nm: 1}\n"
      "T_ctrl: []\n");
  const auto model = rotors_mujoco::load_model(config);
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
  require(data != nullptr, "Could not allocate position test data");
  rotors_mujoco::MujocoJointActuators joints(*model, *data, config);
  const int servo = mj_name2id(model.get(), mjOBJ_ACTUATOR, "servo");
  const int rotor = mj_name2id(model.get(), mjOBJ_ACTUATOR, "rotor");
  const int hinge = mj_name2id(model.get(), mjOBJ_JOINT, "hinge");
  require(servo >= 0 && rotor >= 0 && hinge >= 0, "Missing position test bindings");

  data->ctrl[rotor] = 0.3;
  mj_step1(model.get(), data.get());
  joints.apply({0.2}, {});
  require(data->ctrl[servo] == 1.0, "Position mode did not saturate positive effort");
  require(data->ctrl[rotor] == 0.3, "Joint control overwrote the rotor command");
  mj_step2(model.get(), data.get());

  for (int i = 0; i < 2000; ++i) {
    mj_step1(model.get(), data.get());
    joints.apply({0.2}, {});
    mj_step2(model.get(), data.get());
  }
  require(std::abs(data->qpos[model->jnt_qposadr[hinge]] - 0.2) < 0.005,
          "Position mode did not track the hinge angle");

  mj_resetData(model.get(), data.get());
  joints.reset();
  joints.apply({0.0}, {});
  require(data->ctrl[servo] == 0.0, "Reset left a position error in the PID state");
  joints.apply({-0.2}, {});
  require(data->ctrl[servo] == -1.0, "Position mode did not saturate negative effort");
}

void test_torque() {
  const auto config = read_config("T_ctrl:\n  - {joint: hinge, actuator: servo, max_torque_nm: 1}\n");
  const auto model = rotors_mujoco::load_model(config);
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
  require(data != nullptr, "Could not allocate torque test data");
  rotors_mujoco::MujocoJointActuators joints(*model, *data, config);
  const int servo = mj_name2id(model.get(), mjOBJ_ACTUATOR, "servo");
  require(servo >= 0, "Missing torque test binding");
  for (double sign : {1.0, -1.0}) {
    mj_step1(model.get(), data.get());
    joints.apply({}, {2.0 * sign});
    require(data->ctrl[servo] == sign, "Torque mode did not saturate the signed command");
    mj_step2(model.get(), data.get());
    require(data->actuator_force[servo] == sign, "MuJoCo did not apply the signed torque");
  }
  bool rejected = false;
  try {
    joints.apply({}, {std::numeric_limits<double>::quiet_NaN()});
  } catch (const std::runtime_error&) {
    rejected = true;
  }
  require(rejected && data->ctrl[servo] == -1.0, "Invalid command changed the torque channel");

  const auto bench = rotors_mujoco::load_model(config, rotors_mujoco::ModelMode::RotorBench);
  require(bench->nu == 1 && mj_name2id(bench.get(), mjOBJ_ACTUATOR, "rotor") >= 0,
          "The rotor bench must retain the rotor actuator");
}

void test_vehicle_site() {
  auto config = read_config("");
  const auto model = rotors_mujoco::load_model(config, rotors_mujoco::ModelMode::FullWithImu);
  const int site = mj_name2id(model.get(), mjOBJ_SITE, "vehicle_frame");
  const int sensor = mj_name2id(model.get(), mjOBJ_SENSOR, rotors_mujoco::kBodyAccelerometerName);
  require(site >= 0 && sensor >= 0 && model->sensor_objtype[sensor] == mjOBJ_SITE &&
              model->sensor_objid[sensor] == site,
          "The accelerometer must use the configured site");

  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
  require(data != nullptr, "Could not allocate vehicle site test data");
  rotors_mujoco::MujocoRotors rotors(*model, *data, config);
  require(rotors.bindings().front().parent_body_id == model->site_bodyid[site],
          "Rotor binding must use the site's parent body");

  config.body = "vehicle";
  try {
    rotors_mujoco::load_model(config, rotors_mujoco::ModelMode::FullWithImu);
  } catch (const std::runtime_error& error) {
    require(std::string_view(error.what()).find("existing MJCF site: vehicle") !=
                std::string_view::npos,
            error.what());
    return;
  }
  throw std::runtime_error("The loader accepted a body name without a matching site");
}

}  // namespace

int main() {
  try {
    write_file(kScene, R"(<mujoco>
  <compiler angle="radian"/>
  <option gravity="0 0 0" timestep="0.002"/>
  <default><geom contype="0" conaffinity="0"/></default>
  <worldbody>
    <body name="vehicle">
      <site name="vehicle_frame" pos="0.2 0 0" euler="0 1.5707963267948966 0"/>
      <body><joint name="rotor" type="hinge"/><geom size="0.1" mass="1"/></body>
      <body><joint name="hinge" type="hinge" range="-1 1" damping="0.5" armature="0.2"/>
        <geom size="0.1" mass="1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <position name="rotor" joint="rotor" kp="1"/>
    <position name="servo" joint="hinge" kp="3" timeconst="0.01" ctrlrange="-0.1 0.1" forcerange="-0.15 0.15"/>
  </actuator>
</mujoco>)");
    const auto legacy = read_config("");
    require(legacy.joint_actuators.empty(), "Optional groups should default to empty");
    const auto model = rotors_mujoco::load_model(legacy);
    const int servo = mj_name2id(model.get(), mjOBJ_ACTUATOR, "servo");
    require(servo >= 0 && model->actuator_biastype[servo] == mjBIAS_AFFINE,
            "Omitting the groups should preserve the MJCF servo");
    rejects_config("P_pid: [{joint: hinge, kp: 1, max_torque_nm: 1}]\n"
                   "T_ctrl: [{joint: hinge, max_torque_nm: 1}]\n", "Joint configured more than once");
    rejects_config("T_ctrl: [{joint: hinge, actuator: rotor, max_torque_nm: 1}]\n",
                   "Actuator configured more than once");
    rejects_config("T_ctrl: [{joint: hinge, max_torque_nm: -1}]\n", "max_torque_nm");
    rejects_config("P_pid: [{joint: hinge, kp: 1, ki: 1, max_torque_nm: 1}]\n", "integral_limit_nm");
    test_position();
    test_torque();
    test_vehicle_site();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
