#include "rotors_mujoco/adapter.hpp"

#ifdef ROTORS_MUJOCO_HAS_VIEWER
#include "mujoco_viewer.hpp"
#endif

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rotors_mujoco_ros/msg/actuator_command.hpp>
#include <rotors_mujoco_ros/msg/sim_state.hpp>
#include <rotors_mujoco_ros/msg/sitl_feedback.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using geometry_msgs::msg::Pose;
using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::Vector3;
using rotors_mujoco_ros::msg::ActuatorCommand;
using rotors_mujoco_ros::msg::SimState;
using rotors_mujoco_ros::msg::SitlFeedback;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::JointState;
using DataPtr = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

struct FramePublisher {
  int site_id;
  rclcpp::Publisher<PoseStamped>::SharedPtr publisher;
  PoseStamped message;
};

void set_vector(Vector3& vector, const mjtNum* values) {
  vector.x = values[0];
  vector.y = values[1];
  vector.z = values[2];
}

void set_pose(Pose& pose, const mjtNum* position, const mjtNum* orientation) {
  pose.position.x = position[0];
  pose.position.y = position[1];
  pose.position.z = position[2];
  pose.orientation.w = orientation[0];
  pose.orientation.x = orientation[1];
  pose.orientation.y = orientation[2];
  pose.orientation.z = orientation[3];
}

void set_world_rpy(Vector3& rpy, const mjtNum* rotation) {
  // MuJoCo stores the site-to-world rotation in row-major order.
  // Decompose it as Rz(yaw) * Ry(pitch) * Rx(roll).
  const double cos_pitch = std::hypot(rotation[0], rotation[3]);
  rpy.y = std::atan2(-rotation[6], cos_pitch);
  if (cos_pitch < 1e-8) {
    // At gimbal lock, use zero roll and put the remaining rotation in yaw.
    rpy.x = 0.0;
    rpy.z = std::atan2(-rotation[1], rotation[4]);
    return;
  }
  rpy.x = std::atan2(rotation[7], rotation[8]);
  rpy.z = std::atan2(rotation[3], rotation[0]);
}

DataPtr make_data(const mjModel& model) {
  DataPtr data(mj_makeData(&model), mj_deleteData);
  if (!data) {
    throw std::runtime_error("Could not allocate MuJoCo simulation data");
  }
  return data;
}

bool valid_update(const std::vector<double>& update, const std::vector<double>& targets) {
  return update.empty() ||
         (update.size() == targets.size() &&
          std::all_of(update.begin(), update.end(), [](double value) { return std::isfinite(value); }));
}

double publication_period(rclcpp::Node& node, const std::string& name,
                          double rate, double timestep) {
  // An empty parameter selects the model YAML value.
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  const auto value = node.declare_parameter(name, rclcpp::ParameterValue(std::string{}), descriptor);
  if (value.get_type() == rclcpp::PARAMETER_DOUBLE) {
    rate = value.get<double>();
  } else if (value.get_type() == rclcpp::PARAMETER_INTEGER) {
    rate = static_cast<double>(value.get<std::int64_t>());
  } else if (value.get_type() != rclcpp::PARAMETER_STRING || !value.get<std::string>().empty()) {
    throw std::runtime_error(name + " must be a number in Hz");
  }
  if (!std::isfinite(rate) || rate <= 0.0 || !std::isfinite(1.0 / rate)) {
    throw std::runtime_error(name + " must be a positive finite rate in Hz");
  }
  return std::max(timestep, 1.0 / rate);
}

class SimNode {
 public:
  SimNode(rclcpp::Node& node, const rotors_mujoco::VehicleConfig& config)
      : node_(node),
        model_(rotors_mujoco::load_model(config, rotors_mujoco::ModelMode::FullWithImu)),
        data_(make_data(*model_)),
        rotors_(*model_, *data_, config),
        joints_(*model_, *data_, config),
        rotor_targets_(config.rotors.size(), 0.0) {
    const int accelerometer_id = mj_name2id(model_.get(), mjOBJ_SENSOR,
                                           rotors_mujoco::kBodyAccelerometerName);
    if (accelerometer_id < 0) {
      throw std::runtime_error("The model is missing the body accelerometer");
    }
    body_site_id_ = model_->sensor_objid[accelerometer_id];
    accelerometer_address_ = model_->sensor_adr[accelerometer_id];

    // The actuator adapters validate these names against the loaded model.
    for (const auto& actuator : config.joint_actuators) {
      const int id = mj_name2id(model_.get(), mjOBJ_JOINT, actuator.joint.c_str());
      state_joint_ids_.push_back(id);
      joint_state_.name.push_back(actuator.joint);
      if (actuator.motor.mode == rotors::MotorMode::Position) {
        position_targets_.push_back(data_->qpos[model_->jnt_qposadr[id]]);
      } else {
        torque_targets_.push_back(0.0);
      }
    }

    state_period_ = publication_period(node, "publish_rate", config.publish_rate, model_->opt.timestep);
    imu_period_ = publication_period(node, "imu_publish_rate", config.imu_publish_rate, model_->opt.timestep);

    sim_state_.header.frame_id = node.declare_parameter<std::string>("world_frame", "world");
    sim_state_.child_frame_id = node.declare_parameter<std::string>("body_frame", "base_link");
    imu_.header.frame_id = sim_state_.child_frame_id;
    imu_.orientation.w = 0.0;
    imu_.orientation_covariance[0] = -1.0;
    for (const auto& frame : config.frames) {
      const int site_id = mj_name2id(model_.get(), mjOBJ_SITE, frame.site.c_str());
      if (site_id < 0) {
        throw std::runtime_error("Frame " + frame.name + " refers to a missing MJCF site: " + frame.site);
      }
      frame_publishers_.push_back({
          site_id, node.create_publisher<PoseStamped>("frames/" + frame.name + "/pose", 1), PoseStamped{}});
    }
    if (!config.world_scene.path.empty()) {
      const std::string prefix(rotors_mujoco::kWorldScenePrefix);
      constexpr auto topic_chars = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_";
      for (int site_id = 0; site_id < model_->nsite; ++site_id) {
        const char* raw_name = mj_id2name(model_.get(), mjOBJ_SITE, site_id);
        if (!raw_name) continue;
        std::string site_name(raw_name);
        if (site_name.rfind(prefix, 0) != 0) continue;
        std::string topic_seg = site_name.substr(prefix.size());
        if (topic_seg.empty() || topic_seg.find_first_not_of(topic_chars) != std::string::npos) continue;
        frame_publishers_.push_back({
            site_id, node.create_publisher<PoseStamped>("scene/" + topic_seg + "/pose", 1), PoseStamped{}});
      }
      RCLCPP_INFO(node_.get_logger(),
                  "Attached world_scene '%s' at pos=[%.3f, %.3f, %.3f] m, rpy=[%.2f, %.2f, %.2f] deg",
                  config.world_scene.path.c_str(),
                  config.world_scene.pos[0], config.world_scene.pos[1], config.world_scene.pos[2],
                  config.world_scene.rpy_deg[0], config.world_scene.rpy_deg[1], config.world_scene.rpy_deg[2]);
    }
    joint_state_.position.resize(state_joint_ids_.size());
    joint_state_.velocity.resize(state_joint_ids_.size());

    joint_state_pub_ = node.create_publisher<JointState>("joint_states", 1);
    sim_state_pub_ = node.create_publisher<SimState>("sim_state", 1);
    imu_pub_ = node.create_publisher<Imu>("imu", 1);
    sitl_feedback_pub_ = node.create_publisher<SitlFeedback>("internal/sitl_feedback", 1);
    command_sub_ = node.create_subscription<ActuatorCommand>(
        config.actuator_cmd_topic, 10, [this](const ActuatorCommand& command) { on_command(command); });
  }

  void run(rclcpp::executors::SingleThreadedExecutor& executor, bool show_viewer) {
#ifdef ROTORS_MUJOCO_HAS_VIEWER
    std::unique_ptr<MujocoViewer> viewer;
    if (show_viewer) {
      viewer = std::make_unique<MujocoViewer>(*model_);
    }
#else
    if (show_viewer) {
      throw std::runtime_error("viewer: true requires SDL2 development libraries. Reconfigure the build after adding SDL2 support.");
    }
#endif
    const double timestep = model_->opt.timestep;
    rclcpp::WallRate step_rate(1.0 / timestep);
    double until_state = 0.0;
    double until_imu = 0.0;
    while (rclcpp::ok()) {
      // Drain queued commands before stepping, with a bound for continuous traffic.
      executor.spin_all(step_rate.period());
      mj_step1(model_.get(), data_.get());
#ifdef ROTORS_MUJOCO_HAS_VIEWER
      if (viewer && !viewer->update(*data_)) {
        return;
      }
#endif
      const auto& rotor_forces = rotors_.apply(rotor_targets_);
      mju_copy(data_->qfrc_applied, rotor_forces.data(), model_->nv);
      joints_.apply(position_targets_, torque_targets_);

      const bool state_due = until_state <= timestep * 1e-9;
      const bool imu_due = until_imu <= timestep * 1e-9;
      const bool sitl_due = imu_due && sitl_feedback_pub_->get_subscription_count() != 0;
      if (state_due || imu_due) {
        sample_site(state_due || sitl_due, imu_due);
      }
      if (state_due) {
        sample_state();
        until_state += state_period_;
      }
      mj_step2(model_.get(), data_.get());
      if (imu_due) {
        publish_imu(sitl_due);
        until_imu += imu_period_;
      }
      if (state_due) {
        publish_state();
      }
      until_state -= timestep;
      until_imu -= timestep;
      // SIGINT can shut down the context between the loop check and sleep.
      if (!rclcpp::ok()) break;
      step_rate.sleep();
    }
  }

 private:
  void on_command(const ActuatorCommand& command) {
    if (!valid_update(command.rotor_speed_rad_s, rotor_targets_) ||
        !valid_update(command.joint_position_rad, position_targets_) ||
        !valid_update(command.joint_torque_nm, torque_targets_)) {
      RCLCPP_WARN_STREAM_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
          "Ignoring actuator_cmd: supply empty arrays or finite values "
          "for every channel in each updated group (rotors=" << rotor_targets_.size()
          << ", P_pid=" << position_targets_.size() << ", T_ctrl=" << torque_targets_.size() << ")");
      return;
    }
    std::copy(command.rotor_speed_rad_s.begin(), command.rotor_speed_rad_s.end(),
              rotor_targets_.begin());
    std::copy(command.joint_position_rad.begin(), command.joint_position_rad.end(),
              position_targets_.begin());
    std::copy(command.joint_torque_nm.begin(), command.joint_torque_nm.end(),
              torque_targets_.begin());
  }

  void sample_site(bool pose_due, bool imu_due) {
    const auto stamp = node_.get_clock()->now();
    mjtNum velocity[6]{};
    mj_objectVelocity(model_.get(), data_.get(), mjOBJ_SITE, body_site_id_, velocity, 1);
    if (pose_due) {
      sim_state_.header.stamp = stamp;
      sim_state_.sim_time_s = data_->time;
      const mjtNum* position = data_->site_xpos + 3 * body_site_id_;
      mjtNum orientation[4];
      mju_mat2Quat(orientation, data_->site_xmat + 9 * body_site_id_);
      set_pose(sim_state_.pose_world, position, orientation);
      set_vector(sim_state_.linear_velocity_body_m_s, velocity + 3);
    }
    if (imu_due) {
      imu_.header.stamp = stamp;
      set_vector(imu_.angular_velocity, velocity);
    }
  }

  void sample_state() {
    joint_state_.header.stamp = sim_state_.header.stamp;
    set_world_rpy(sim_state_.rpy_world_rad, data_->site_xmat + 9 * body_site_id_);

    for (std::size_t i = 0; i < state_joint_ids_.size(); ++i) {
      const int id = state_joint_ids_[i];
      joint_state_.position[i] = data_->qpos[model_->jnt_qposadr[id]];
      joint_state_.velocity[i] = data_->qvel[model_->jnt_dofadr[id]];
    }

    for (auto& frame : frame_publishers_) {
      const mjtNum* site_position = data_->site_xpos + 3 * frame.site_id;
      mjtNum site_orientation[4];
      mju_mat2Quat(site_orientation, data_->site_xmat + 9 * frame.site_id);
      frame.message.header = sim_state_.header;
      set_pose(frame.message.pose, site_position, site_orientation);
    }
  }

  void publish_imu(bool sitl_due) {
    // mj_step2 calculates accelerometer data before it integrates the sampled state.
    set_vector(imu_.linear_acceleration, data_->sensordata + accelerometer_address_);
    imu_pub_->publish(imu_);
    if (sitl_due) {
      SitlFeedback feedback;
      feedback.header = sim_state_.header;
      feedback.pose_world = sim_state_.pose_world;
      feedback.linear_velocity_body_m_s = sim_state_.linear_velocity_body_m_s;
      feedback.imu = imu_;
      feedback.sim_time_s = sim_state_.sim_time_s;
      sitl_feedback_pub_->publish(feedback);
    }
  }

  void publish_state() {
    joint_state_pub_->publish(joint_state_);
    sim_state_pub_->publish(sim_state_);
    for (const auto& frame : frame_publishers_) {
      frame.publisher->publish(frame.message);
    }
  }

  rclcpp::Node& node_;
  rotors_mujoco::ModelPtr model_;
  DataPtr data_;
  rotors_mujoco::MujocoRotors rotors_;
  rotors_mujoco::MujocoJointActuators joints_;
  int body_site_id_;
  int accelerometer_address_;
  std::vector<double> rotor_targets_;
  std::vector<double> position_targets_;
  std::vector<double> torque_targets_;
  double state_period_;
  double imu_period_;
  std::vector<int> state_joint_ids_;
  JointState joint_state_;
  SimState sim_state_;
  Imu imu_;
  std::vector<FramePublisher> frame_publishers_;
  rclcpp::Publisher<JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<SimState>::SharedPtr sim_state_pub_;
  rclcpp::Publisher<Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<SitlFeedback>::SharedPtr sitl_feedback_pub_;
  rclcpp::Subscription<ActuatorCommand>::SharedPtr command_sub_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    const auto node = std::make_shared<rclcpp::Node>("mujoco_sim", "/robot_sim");
    const auto sim_config = node->declare_parameter<std::string>("sim_config", "");
    auto config_path = std::filesystem::path(sim_config);
    if (config_path.empty()) {
      const auto share = ament_index_cpp::get_package_share_directory("rotors_mujoco_ros");
      // A symlink-installed selector can reference models added to the source tree after building.
      config_path = std::filesystem::canonical(std::filesystem::path(share) / "model.yaml");
    }
    const auto config = rotors_mujoco::read_config(config_path);
    SimNode simulation(*node, config);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    simulation.run(executor, config.viewer);
  } catch (const std::exception& error) {
    RCLCPP_FATAL_STREAM(rclcpp::get_logger("mujoco_sim"), error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
