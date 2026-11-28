# 从 Onshape 导出到 RotorS + MuJoCo

Onshape-to-Robot 生成 `scene.xml`、`robot.xml` 和 `assets/`。把三者保留在同一个导出目录，用 YAML 记录模型和电机通道的对应关系。C++ 适配层把仿真关节的速度和坐标交给 RotorS，再把它返回的力、力矩和关节速度指令交给 MuJoCo。

| 路径 | 内容 |
| --- | --- |
| `rotors/` | 原有 RotorS 电机模型库 |
| `mujoco_adapter/` | YAML 读取、MJCF 加载和执行器转换、逐步施力 |
| `model.yaml` | 选择默认模型 YAML，设置 ROS 仿真窗口、话题发布频率和执行器指令订阅话题 |
| `config/nchex.yaml` | 现有六旋翼与 Delta 模型的配置 |
| `apps/rotors_test.cpp` | 通用模型检查、单桨阶跃及多桨回放 |
| `ros2/rotors_mujoco_ros/` | ROS2 消息、C++ 仿真节点和启动文件 |

## 编译

需要 C++17、CMake、MuJoCo 开发库和 yaml-cpp（Ubuntu 软件包为 `libyaml-cpp-dev`）。下面的命令从 `mujoco仿真流程` 目录运行，并假定当前 Python 环境已安装所用的 MuJoCo。

```bash
cmake -S rotors_mujoco -B rotors_mujoco/build \
  -DMUJOCO_ROOT="$(python -c 'import mujoco, pathlib; print(pathlib.Path(mujoco.__file__).parent)')"
cmake --build rotors_mujoco/build -j
```

也可以把 `MUJOCO_ROOT` 指向含有 `include/` 与 `lib/` 的 SDK 目录。通过 CMake 安装的 `mujoco::mujoco` 可以直接查找。

## 验证一个机型

先在工程根目录的 `model.yaml` 中用 `model_config` 选择模型。该字段可以使用绝对路径，也可以使用相对于 `model.yaml` 所在目录的路径。下面以默认的 `config/nchex.yaml` 为例。

```bash
rotors_mujoco/build/rotors_test check
rotors_mujoco/build/rotors_test step joint1 300 0.5 > step.csv
rotors_mujoco/build/rotors_test replay rotors_mujoco/config/nchex_replay.csv > replay.csv
```

临时指定其他配置时，可以在子命令后传入 YAML 路径，例如 `rotors_test check /path/to/vehicle.yaml`。省略该参数时，程序读取编译时所用仓库里的 `model.yaml`。

- `check` 加载完整模型并报告旋翼通道、执行器、桨轴、施力点和父刚体。完整模型加载时还会校验启用的关节执行器配置。
- `step` 从零转速起对指定关节给阶跃，`replay` 按 CSV 时间序列给各桨转速。这两个命令使用固定台架，机身和机械臂保持导出姿态，桨轴由 MuJoCo 的速度伺服驱动。台架会禁用重力和接触，方便在填入实测质量前验证转速与载荷。
- 输出 CSV 每个采样时刻为每个桨记录一行。目标值与 RotorS 实际桨转速用 rad/s，实际值的符号按推力轴的右手规则。表中还记录了有符号的轴向反扭矩和世界系力、力矩。回放 CSV 第一列是从 0 开始、严格递增的仿真时间，后面的关节列按配置顺序排列。目标转速保持到下一条指令到达。

## 换一个模型

1. 把 Onshape-to-Robot 的新导出放在独立目录。为旋翼的转动配合设置稳定的 `dof_` 名称，把导出工具用的 `config.json` 放进该目录，再运行 `onshape-to-robot <导出目录>` 或通过网页工具导出。YAML 填 MJCF 中的关节名。
2. 复制一份 YAML，修改 `scene`（相对 YAML 文件的路径），并在 `body` 填写机身参考 site 的名称。例如，把 Onshape 的 `frame_nchex` 挂在机身上，导出为 `<site name="nchex">` 后填写 `body: nchex`。加载时需要找到该 site，旋翼必须位于 site 所属刚体的分支下。按控制通道顺序列出各桨的铰链。
3. 为每个桨填入 `spin`（`CW` 或 `CCW`，沿正推力轴回看桨盘定义）和 `axis_sign`（正推力与 MJCF 关节正轴同向取 `1`，反向取 `-1`）。施力点默认取关节锚点，特殊模型可填桨叶刚体上的 `force_site`。执行器名默认等于关节名，名称有区别时填写 `actuator`。
4. 把工程根目录 `model.yaml` 的 `model_config` 指向新模型 YAML，运行 `check` 检查绑定，再用新模型的关节名运行 `step`。目前 `nchex` 的通道顺序、CW/CCW 和电机参数是台架示例，接控制器前按实际分配表及标定数据填写。伺服增益 `velocity_gain` 可按机型设置，单个旋翼也可覆盖 `velocity_gain` 和 `motor` 参数。

## 从 C++ 仿真或控制器调用

链接 CMake 目标 `rotors::mujoco_adapter`。用 `load_model(config)` 取得完整模型，用 `mj_makeData` 创建仿真数据，再构造 `MujocoRotors`。每个仿真实例持有自己的适配器和电机滤波状态。

```cpp
mj_step1(model.get(), data.get());
const auto& rotor_forces = rotors.apply(target_rad_s, wind_world_m_s);
mju_copy(data->qfrc_applied, rotor_forces.data(), model->nv);
mj_step2(model.get(), data.get());
```

`apply` 只写所绑定的旋翼执行器，并返回本物理步旋翼的广义力。还存在其他外力时，在写入 `qfrc_applied` 前把它们与旋翼贡献相加。主程序可用 `telemetry()` 读取逐桨状态。用 `mj_resetData` 重启时，同步调用 `rotors.reset()`。分步仿真使用 Euler 或隐式单步积分器。

## 配置关节位置 PID 和力矩控制

在 YAML 中和 `rotors` 并列配置。示例中的关节名、PID 增益和力矩限幅按实际模型填写。

```yaml
P_pid:
  - {joint: arm_joint_1, kp: 5.0, ki: 0.0, kd: 0.1, max_torque_nm: 1.0}
T_ctrl:
  - {joint: arm_joint_2, max_torque_nm: 1.0}
```

- 每个关节和执行器只能配置一次。`actuator` 默认取 `joint` 的名字。`P_pid` 和 `T_ctrl` 可省略或写 `[]`。`rotors` 至少填写一个通道。
- `P_pid` 接收目标关节角（rad），通过 RotorS 位置 PID 计算关节力矩。`T_ctrl` 接收目标关节力矩（N·m）。两种模式共用 `max_torque_nm` 双向限幅。`ki` 和 `kd` 可省略，默认为零。`ki` 大于零时，填写正数 `integral_limit_nm` 作为积分项的力矩限幅。
- 完整模型加载会把配置的铰链执行器在内存中转换成 `gear=1` 的力矩执行器。力矩的正方向遵循 MJCF 关节轴。只验证旋翼的固定台架继续使用旋翼通道。

用完整模型和仿真数据构造 `MujocoJointActuators(*model, *data, config)`。在 `mj_step1` 和 `mj_step2` 之间调用 `joints.apply(target_positions_rad, target_torques_nm)`，两个输入分别按各自 YAML 列表排序，空列表传空向量。关节适配器将力矩写入 `data->ctrl`。仿真复位时同步调用 `joints.reset()`。

构建后可进入构建目录，运行 `ctest --output-on-failure` 验证独立铰链测试。

## ROS2 接口

`rotors_mujoco_ros` 使用 ament_cmake 和 rclcpp，复用 `rotors::mujoco_adapter` 运行完整的 MuJoCo 模型。按[依赖.md](../依赖.md)安装 Ubuntu 24.04 和 ROS2 Jazzy 所需依赖后，在包含 `rotors_mujoco/` 和 `mujoco-4.0.1/` 的 `mujoco_sim` 目录执行。

```bash
bash build_ros2.sh
source build/ros2/setup.bash
ros2 launch build/ros2/launch/sim.launch.py
```

从 `build/ros2/launch/sim.launch.py` 启动时，节点会从源码的 `model.yaml` 解析机型路径。导入新机型后手动重启即可。可用 `sim_config:=/path/to/model.yaml` 临时指定另一份模型选择配置，也可以直接传入机型 YAML。

### 窗口模式

在 `model.yaml` 中设置 `viewer: true` 打开窗口，设置 `viewer: false` 无窗口运行。窗口显示 ROS 节点正在推进的同一份 MuJoCo 状态。窗口由 SDL2 创建，渲染使用项目随附的 MuJoCo SDK。

```bash
bash build_ros2.sh --cmake-clean-cache
source build/ros2/setup.bash
ros2 launch build/ros2/launch/sim.launch.py
```

左键拖动旋转视角，右键拖动平移，滚轮缩放。关闭窗口会结束本次仿真。

### 话题

| 仿真节点 | 话题名 | 消息类型 | 数据 |
| --- | --- | --- | --- |
| 订阅 | `/robot_sim/actuator_cmd`（默认，可配置） | `rotors_mujoco_ros/msg/ActuatorCommand` | `rotor_speed_rad_s`（`rotors`，rad/s）、`joint_position_rad`（`P_pid`，rad）、`joint_torque_nm`（`T_ctrl`，N·m） |
| 发布 | `/robot_sim/joint_states` | `sensor_msgs/msg/JointState` | `P_pid` 和 `T_ctrl` 中关节的名称、实际角度和角速度，单位为 rad 和 rad/s |
| 发布 | `/robot_sim/sim_state` | `rotors_mujoco_ros/msg/SimState` | 机身位姿 `pose_world`、欧拉角 `rpy_world_rad`、线速度 `linear_velocity_body_m_s` 和仿真时间 |
| 发布 | `/robot_sim/imu` | `sensor_msgs/msg/Imu` | 机身三轴角速度和加速度计读数 |

`model.yaml` 的 `ros_topics.actuator_cmd` 指定仿真订阅的执行器指令话题。留空或省略时订阅 `/robot_sim/actuator_cmd`。用自定义发布端时，把该项填为发布端使用的完整话题名，再重启仿真节点。

每组指令按对应 YAML 列表顺序填写。空数组沿用该组当前目标，非空数组须包含该组全部通道的有限数值。启动时，转速和力矩目标为零，位置目标取模型的初始关节角。`ActuatorCommand.header` 可记录发送时间，节点使用收到的最新有效目标推进下一仿真步。

`joint_states` 按模型 YAML 的顺序先发布 `P_pid` 组，再发布 `T_ctrl` 组。两组都为空时，消息的名称、位置和速度数组也为空。根目录 `model.yaml` 中的 `publish_rate` 设为 100 Hz，用于 `sim_state`、`joint_states` 和可选 site 位姿。`imu_publish_rate` 设为 500 Hz，用于 IMU 和 SITL 同步反馈。改完 YAML 后重启仿真节点即可生效，也可以用同名 `ros2 launch` 参数临时覆盖。同一仿真步的消息共用 ROS 时间戳，两路频率上限均由 MJCF 的物理步长决定。

MuJoCo 世界系采用 ENU（`+X` 东、`+Y` 北、`+Z` 上），`sim_state.pose_world` 和额外 site 的位姿都用该坐标系。`rpy_world_rad` 是 `pose_world.orientation` 对应的 ZYX 欧拉角，`x` 为 roll、`y` 为 pitch、`z` 为 yaw，单位 rad。`world_frame` 是世界系的 ROS 名称，默认 `world`。机身坐标轴和测量点由模型 YAML 的 `body` 所指的 MJCF site 决定，`body_frame` 是其 ROS 名称，默认 `base_link`。线速度、角速度和加速度计读数沿 site 轴向表达。`/robot_sim/imu` 以 `orientation_covariance[0] = -1` 标记姿态不可用。

当有订阅者时，节点在 `/robot_sim/internal/sitl_feedback` 按 IMU 频率发布同步反馈，包含同一仿真步的位姿、线速度、IMU 和仿真时间。

以 `nchex.yaml` 的六个旋翼为例，可以单独给转速通道发一条消息。

```bash
ros2 topic pub --once /robot_sim/actuator_cmd rotors_mujoco_ros/msg/ActuatorCommand \
  '{header: auto, rotor_speed_rad_s: [300, 300, 300, 300, 300, 300], joint_position_rad: [], joint_torque_nm: []}'
```

C++ 控制器可依赖 `rotors_mujoco_ros` 来使用消息头文件 `rotors_mujoco_ros/msg/actuator_command.hpp`。控制器可以使用表中的绝对话题名，也可以放在 `/robot_sim` 命名空间下使用相对话题名。从关节反馈中按 `name` 找到所需关节，再通过相同索引读取 `position` 和 `velocity`。
