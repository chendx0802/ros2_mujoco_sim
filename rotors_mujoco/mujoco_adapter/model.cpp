#include "rotors_mujoco/adapter.hpp"

#include "config.hpp"

#include <cmath>
#include <stdexcept>
#include <unordered_set>

namespace rotors_mujoco {
namespace {

mjsActuator* bind_actuator(mjSpec& spec, const std::string& joint_name,
                           const std::string& actuator_name) {
  auto* joint = mjs_findElement(&spec, mjOBJ_JOINT, joint_name.c_str());
  if (!joint || mjs_asJoint(joint)->type != mjJNT_HINGE) {
    throw std::runtime_error("Actuator must reference an existing hinge: " + joint_name);
  }

  auto* selected = mjs_findElement(&spec, mjOBJ_ACTUATOR, actuator_name.c_str());
  for (auto* e = mjs_firstElement(&spec, mjOBJ_ACTUATOR); e; e = mjs_nextElement(&spec, e)) {
    const auto* a = mjs_asActuator(e);
    const bool direct = a->trntype == mjTRN_JOINT || a->trntype == mjTRN_JOINTINPARENT;
    const bool drives_joint = direct && mjs_getString(a->target) == joint_name;
    if ((e == selected) != drives_joint) {
      throw std::runtime_error(joint_name + ": conflicting actuator " +
                               mjs_getString(mjs_getName(e)) + "; expected " + actuator_name);
    }
  }

  auto* actuator = selected ? mjs_asActuator(selected) : mjs_addActuator(&spec, nullptr);
  if (!actuator || (!selected && mjs_setName(actuator->element, actuator_name.c_str()) != 0)) {
    throw std::runtime_error("Cannot create actuator " + actuator_name);
  }
  actuator->trntype = mjTRN_JOINT;
  mjs_setString(actuator->target, joint_name.c_str());
  actuator->gear[0] = 1;
  return actuator;
}

void configure_actuator(mjSpec& spec, const RotorConfig& rotor) {
  auto* actuator = bind_actuator(spec, rotor.joint, rotor.actuator);
  // The exported position bounds would have the wrong units for a velocity control.
  actuator->ctrllimited = mjLIMITED_FALSE;
  actuator->ctrlrange[0] = actuator->ctrlrange[1] = 0;
  actuator->inheritrange = 0;
  if (const char* error = mjs_setToVelocity(actuator, rotor.velocity_gain); error && *error) {
    throw std::runtime_error(rotor.actuator + ": " + error);
  }
}

void configure_actuator(mjSpec& spec, const JointActuatorConfig& config) {
  auto* actuator = bind_actuator(spec, config.joint, config.actuator);
  if (actuator->plugin.active) {
    throw std::runtime_error(config.actuator + ": a plugin actuator cannot be converted to torque control");
  }
  if (const char* error = mjs_setToMotor(actuator); error && *error) {
    throw std::runtime_error(config.actuator + ": " + error);
  }

  // Replace any inherited position/activation limits with joint torque limits.
  const double limit = config.motor.max_joint_effort_nm;
  actuator->inheritrange = 0;
  actuator->actdim = 0;
  actuator->actlimited = mjLIMITED_FALSE;
  actuator->actrange[0] = actuator->actrange[1] = 0;
  actuator->ctrllimited = actuator->forcelimited = mjLIMITED_TRUE;
  actuator->ctrlrange[0] = actuator->forcerange[0] = -limit;
  actuator->ctrlrange[1] = actuator->forcerange[1] = limit;
}

void add_body_accelerometer(mjSpec& spec, const std::string& site_name) {
  if (spec.option.disableflags & mjDSBL_SENSOR) {
    throw std::runtime_error("Enable MuJoCo sensors in the MJCF to publish IMU feedback");
  }

  auto* sensor = mjs_addSensor(&spec);
  if (!sensor || mjs_setName(sensor->element, kBodyAccelerometerName) != 0) {
    throw std::runtime_error("Could not create the body accelerometer");
  }
  sensor->type = mjSENS_ACCELEROMETER;
  sensor->objtype = mjOBJ_SITE;
  mjs_setString(sensor->objname, site_name.c_str());
}

void quat_from_zyx_deg(const std::array<double, 3>& rpy_deg, double out[4]) {
  constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
  const double hr = 0.5 * rpy_deg[0] * kDegToRad;
  const double hp = 0.5 * rpy_deg[1] * kDegToRad;
  const double hy = 0.5 * rpy_deg[2] * kDegToRad;
  const double cr = std::cos(hr), sr = std::sin(hr);
  const double cp = std::cos(hp), sp = std::sin(hp);
  const double cy = std::cos(hy), sy = std::sin(hy);
  const double w = cr * cp * cy + sr * sp * sy;
  const double x = sr * cp * cy - cr * sp * sy;
  const double y = cr * sp * cy + sr * cp * sy;
  const double z = cr * cp * sy - sr * sp * cy;
  const double norm = std::sqrt(w * w + x * x + y * y + z * z);
  if (norm > 0.0) {
    out[0] = w / norm;
    out[1] = x / norm;
    out[2] = y / norm;
    out[3] = z / norm;
  } else {
    out[0] = 1.0;
    out[1] = out[2] = out[3] = 0.0;
  }
}

void attach_world_scene(mjSpec& spec, const WorldSceneConfig& world_scene) {
  if (world_scene.path.empty()) {
    return;
  }
  const auto env_path = world_scene.path.string();
  char error[1024]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> env_spec(
      mj_parseXML(env_path.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
  if (!env_spec) {
    throw std::runtime_error(env_path + ": " + error);
  }
  auto* world = mjs_findBody(&spec, "world");
  if (!world) {
    throw std::runtime_error("Could not find world body when attaching scene: " + env_path);
  }
  auto* frame = mjs_addFrame(world, nullptr);
  if (!frame) {
    throw std::runtime_error("Could not create frame for world scene: " + env_path);
  }
  for (int i = 0; i < 3; ++i) {
    frame->pos[i] = world_scene.pos[i];
  }
  quat_from_zyx_deg(world_scene.rpy_deg, frame->quat);
  if (!mjs_attach(frame->element, env_spec->element, kWorldScenePrefix, "")) {
    const char* attach_error = mjs_getError(&spec);
    throw std::runtime_error(env_path + ": failed to attach world scene" +
                             (attach_error && *attach_error ? std::string(": ") + attach_error : ""));
  }
}

void prepare_bench(mjSpec& spec, const VehicleConfig& config) {
  std::unordered_set<std::string> joint_names, actuator_names;
  for (const auto& rotor : config.rotors) {
    joint_names.insert(rotor.joint);
    actuator_names.insert(rotor.actuator);
  }

  // Freeze the assembly at its exported pose while retaining the rotor hinges.
  // Remove elements that may refer to the removed coordinates.
  for (auto type : {mjOBJ_KEY, mjOBJ_SENSOR, mjOBJ_EQUALITY, mjOBJ_ACTUATOR,
                    mjOBJ_TENDON, mjOBJ_JOINT}) {
    std::vector<mjsElement*> remove;
    for (auto* e = mjs_firstElement(&spec, type); e; e = mjs_nextElement(&spec, e)) {
      const std::string name = mjs_getString(mjs_getName(e));
      if (type == mjOBJ_ACTUATOR && actuator_names.count(name)) continue;
      if (type == mjOBJ_JOINT && joint_names.count(name)) continue;
      remove.push_back(e);
    }
    for (auto* e : remove) {
      if (mjs_delete(&spec, e) != 0) {
        throw std::runtime_error("Could not construct the rotor test bench");
      }
    }
  }
  spec.compiler.fusestatic = false;
  spec.option.disableflags |= mjDSBL_CONTACT | mjDSBL_GRAVITY;
}

}  // namespace

ModelPtr load_model(const VehicleConfig& config, ModelMode mode) {
  detail::validate_config(config);
  const auto scene = config.scene.string();
  char error[1024]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXML(scene.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
  if (!spec) {
    throw std::runtime_error(scene + ": " + error);
  }
  if (!mjs_findElement(spec.get(), mjOBJ_SITE, config.body.c_str())) {
    throw std::runtime_error(scene + ": body must name an existing MJCF site: " + config.body);
  }
  for (const auto& rotor : config.rotors) {
    configure_actuator(*spec, rotor);
  }
  if (mode == ModelMode::RotorBench) {
    prepare_bench(*spec, config);
  } else {
    for (const auto& actuator : config.joint_actuators) {
      configure_actuator(*spec, actuator);
    }
    if (mode == ModelMode::FullWithImu) {
      add_body_accelerometer(*spec, config.body);
    }
    attach_world_scene(*spec, config.world_scene);
  }
  ModelPtr model(mj_compile(spec.get(), nullptr), mj_deleteModel);
  if (!model) {
    throw std::runtime_error(scene + ": " + mjs_getError(spec.get()));
  }
  return model;
}

}  // namespace rotors_mujoco
