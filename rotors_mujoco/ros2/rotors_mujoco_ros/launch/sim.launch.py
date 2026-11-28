from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_simulation(context):
    parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=str)
        for name in ("sim_config", "world_frame", "body_frame")
    }
    for name in ("publish_rate", "imu_publish_rate"):
        value = LaunchConfiguration(name).perform(context)
        if value:
            parameters[name] = float(value)

    build = Path(__file__).resolve().parent.parent
    executable = build / "rotors_mujoco_sim"
    action = {"package": "rotors_mujoco_ros", "executable": "rotors_mujoco_sim"}
    if executable.is_file():
        action = {"executable": str(executable)}
        if not LaunchConfiguration("sim_config").perform(context):
            model = build / "ament_cmake_index/share/rotors_mujoco_ros/model.yaml"
            parameters["sim_config"] = ParameterValue(str(model.resolve()), value_type=str)

    return [
        Node(
            **action,
            name="mujoco_sim",
            namespace="/robot_sim",
            output="screen",
            parameters=[parameters],
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "sim_config", default_value="",
            description="Optional path to a model selector or vehicle YAML",
        ),
        DeclareLaunchArgument(
            "publish_rate", default_value="",
            description="Override the model YAML state publication rate in Hz",
        ),
        DeclareLaunchArgument(
            "imu_publish_rate", default_value="",
            description="Override the model YAML IMU and SITL rate in Hz",
        ),
        DeclareLaunchArgument(
            "world_frame", default_value="world",
            description="ROS frame ID for the ENU world",
        ),
        DeclareLaunchArgument(
            "body_frame", default_value="base_link",
            description="ROS frame ID for the configured MJCF body site",
        ),
        OpaqueFunction(function=launch_simulation),
    ])
