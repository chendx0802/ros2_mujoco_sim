#!/usr/bin/env bash
set -eo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
mujoco_root="$project_dir/mujoco-4.0.1"

if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
  printf '找不到 ROS2 Jazzy 环境，请按 %s/依赖.md 安装。\n' "$project_dir" >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash

if ! command -v cmake >/dev/null; then
  printf '找不到 CMake，请按 %s/依赖.md 安装编译依赖。\n' "$project_dir" >&2
  exit 1
fi
if [[ ! -f "$mujoco_root/include/mujoco/mujoco.h" || ! -f "$mujoco_root/lib/libmujoco.so" ]]; then
  printf 'MuJoCo SDK 不完整，请检查 %s 的 include 和 lib 目录。\n' "$mujoco_root" >&2
  exit 1
fi

# ROSIDL needs an ASCII build path. Each checkout gets its own CMake cache.
project_hash="$(printf '%s' "$project_dir" | sha256sum)"
build_dir="$HOME/.cache/rotors_mujoco/${project_hash:0:12}/build"
if [[ "$build_dir" == *[!ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789/._-]* ]]; then
  build_dir="/tmp/rotors_mujoco_build_$(id -u)/${project_hash:0:12}/build"
fi

configure_options=()
if [[ "${1:-}" == --cmake-clean-cache ]]; then
  configure_options+=(--fresh)
  shift
fi
if [[ "$#" != 0 ]]; then
  printf '用法：bash build_ros2.sh [--cmake-clean-cache]\n' >&2
  exit 1
fi

entry="$project_dir/build/ros2"
if [[ -e "$entry" && ! -L "$entry" ]]; then
  printf '%s 已存在，请移走后重新编译。\n' "$entry" >&2
  exit 1
fi

printf 'ROS2 构建目录 %s\n' "$build_dir"
cmake "${configure_options[@]}" -S "$project_dir/rotors_mujoco/ros2/rotors_mujoco_ros" -B "$build_dir" \
  "-DCMAKE_PREFIX_PATH=/opt/ros/jazzy" "-DMUJOCO_ROOT=$mujoco_root" -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build "$build_dir" --parallel 4

mkdir -p "$project_dir/build"
ln -sfnT "$build_dir" "$entry"
printf '在 mujoco_sim 目录加载并启动\n  source build/ros2/setup.bash\n  ros2 launch build/ros2/launch/sim.launch.py\n'
