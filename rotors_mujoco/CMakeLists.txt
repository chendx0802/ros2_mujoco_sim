cmake_minimum_required(VERSION 3.16)
project(rotors_mujoco LANGUAGES CXX)

set(MUJOCO_ROOT "" CACHE PATH "MuJoCo installation or Python package directory")
if(NOT MUJOCO_ROOT)
  find_package(mujoco CONFIG QUIET)
endif()

if(NOT TARGET mujoco::mujoco)
  if(MUJOCO_ROOT)
    set(mujoco_search_options NO_DEFAULT_PATH)
  endif()
  find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h
    HINTS "${MUJOCO_ROOT}/include" ${mujoco_search_options})
  find_library(MUJOCO_LIBRARY NAMES mujoco
    HINTS "${MUJOCO_ROOT}/lib" "${MUJOCO_ROOT}" ${mujoco_search_options})
  if(NOT MUJOCO_LIBRARY AND MUJOCO_ROOT)
    file(GLOB mujoco_wheel_libraries "${MUJOCO_ROOT}/libmujoco.so.*")
    list(LENGTH mujoco_wheel_libraries mujoco_library_count)
    if(mujoco_library_count EQUAL 1)
      list(GET mujoco_wheel_libraries 0 MUJOCO_LIBRARY)
    endif()
  endif()
  if(NOT MUJOCO_INCLUDE_DIR OR NOT MUJOCO_LIBRARY)
    message(FATAL_ERROR "Set MUJOCO_ROOT to a MuJoCo installation or Python package directory.")
  endif()
  add_library(mujoco::mujoco UNKNOWN IMPORTED)
  set_target_properties(mujoco::mujoco PROPERTIES
    IMPORTED_LOCATION "${MUJOCO_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE_DIR}")
endif()

find_package(yaml-cpp CONFIG REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(yaml_target yaml-cpp::yaml-cpp)
else()
  set(yaml_target yaml-cpp)
endif()

add_subdirectory(rotors)

add_library(rotors_mujoco_adapter
  mujoco_adapter/config.cpp
  mujoco_adapter/model.cpp
  mujoco_adapter/adapter.cpp)
add_library(rotors::mujoco_adapter ALIAS rotors_mujoco_adapter)
target_compile_features(rotors_mujoco_adapter PUBLIC cxx_std_17)
target_compile_definitions(rotors_mujoco_adapter PRIVATE
  "ROTORS_MUJOCO_DEFAULT_CONFIG=\"${CMAKE_CURRENT_SOURCE_DIR}/model.yaml\"")
target_include_directories(rotors_mujoco_adapter PUBLIC mujoco_adapter/include)
target_link_libraries(rotors_mujoco_adapter
  PUBLIC mujoco::mujoco rotors::motor_model
  PRIVATE ${yaml_target})

add_executable(rotors_test apps/rotors_test.cpp)
target_link_libraries(rotors_test PRIVATE rotors::mujoco_adapter)

include(CTest)
if(BUILD_TESTING)
  add_executable(joint_actuators_test mujoco_adapter/tests/joint_actuators_test.cpp)
  target_link_libraries(joint_actuators_test PRIVATE rotors::mujoco_adapter)
  add_test(NAME joint_actuators COMMAND joint_actuators_test)
endif()
