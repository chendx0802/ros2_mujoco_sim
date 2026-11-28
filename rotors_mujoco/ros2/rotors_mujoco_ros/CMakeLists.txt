cmake_minimum_required(VERSION 3.16)
project(rotors_mujoco_ros LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ActuatorCommand.msg"
  "msg/SimState.msg"
  "msg/SitlFeedback.msg"
  DEPENDENCIES geometry_msgs sensor_msgs std_msgs)
rosidl_get_typesupport_target(cpp_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

set(core_dir "${CMAKE_CURRENT_SOURCE_DIR}/../..")
add_subdirectory("${core_dir}" "${CMAKE_CURRENT_BINARY_DIR}/core" EXCLUDE_FROM_ALL)

add_executable(rotors_mujoco_sim src/sim_node.cpp)
ament_target_dependencies(rotors_mujoco_sim
  ament_index_cpp geometry_msgs rcl_interfaces rclcpp sensor_msgs)
target_link_libraries(rotors_mujoco_sim rotors::mujoco_adapter "${cpp_typesupport}")
set_target_properties(rotors_mujoco_sim PROPERTIES INSTALL_RPATH_USE_LINK_PATH ON)

find_package(SDL2 QUIET CONFIG)
if(TARGET SDL2::SDL2)
  target_sources(rotors_mujoco_sim PRIVATE src/mujoco_viewer.cpp)
  target_compile_definitions(rotors_mujoco_sim PRIVATE ROTORS_MUJOCO_HAS_VIEWER)
  target_link_libraries(rotors_mujoco_sim SDL2::SDL2)
endif()

# Expose the build-tree node and messages without invoking CMake install.
configure_file(launch/sim.launch.py launch/sim.launch.py COPYONLY)
configure_file(cmake/build_setup.bash setup.bash COPYONLY)
set(build_share "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_index/share/${PROJECT_NAME}")
file(MAKE_DIRECTORY "${build_share}")
file(CREATE_LINK "${CMAKE_CURRENT_SOURCE_DIR}/msg" "${build_share}/msg" SYMBOLIC)
file(CREATE_LINK "${core_dir}/model.yaml" "${build_share}/model.yaml" SYMBOLIC)

install(TARGETS rotors_mujoco_sim DESTINATION lib/${PROJECT_NAME})
if(BUILD_SHARED_LIBS)
  set_target_properties(rotors_mujoco_adapter PROPERTIES INSTALL_RPATH_USE_LINK_PATH ON)
  install(TARGETS rotors_mujoco_adapter rotors_motor_model LIBRARY DESTINATION lib)
endif()
install(DIRECTORY launch "${core_dir}/config" "${core_dir}/model"
  DESTINATION share/${PROJECT_NAME})
install(FILES "${core_dir}/model.yaml" DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
