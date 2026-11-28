# Source this script to use the ROS2 node and messages directly from the build tree.
source /opt/ros/jazzy/setup.bash
rotors_build_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
export AMENT_PREFIX_PATH="$rotors_build_dir/ament_cmake_index${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export PYTHONPATH="$rotors_build_dir/rosidl_generator_py${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$rotors_build_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
unset rotors_build_dir
