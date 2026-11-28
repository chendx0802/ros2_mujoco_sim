# RotorS 电机库

将 ETH RotorS 的 `GazeboMotorModel` 电机逻辑移植为独立 C++17 库。每台电机保有自己的滤波和 PID 状态，可通过 CMake 的 `rotors::motor_model` 目标链接。

## 编译与验证

在此目录编译并运行测试。

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

## 每步调用

`MotorModel::step(command, sample, dt_s)` 接收目标、当前关节观测和仿真步长。转速模式下，库先用当前关节转速计算载荷，然后更新升降速滤波器，返回下一条关节速度指令。调用方负责采样关节并执行载荷与指令。

| 模式 | `command` | 返回 |
| --- | --- | --- |
| `Velocity` | 目标桨转速，rad/s | 推力、反扭矩、桨盘侧向阻力、滚转力矩、按仿真缩放的关节转速指令 |
| `Position` | 关节目标角度，rad | 经过角度折返和 PID 的关节力矩 |
| `Force` | 关节目标力矩，N·m | 经过上限约束的关节力矩 |

```cpp
#include "rotors/motor_model.hpp"

int main() {
  rotors::MotorParameters params;
  params.turning_direction = rotors::TurningDirection::CounterClockwise;
  rotors::MotorModel motor(params);
  rotors::MotorSample sample;

  // 示例用理想关节跟随上一条速度指令。
  const auto first = motor.step(300.0, sample, 0.002);
  sample.joint_velocity_rad_s = first.joint_velocity_command_rad_s.value();
  const auto second = motor.step(300.0, sample, 0.002);
  return second.thrust_n > 0.0 ? 0 : 1;
}
```

- `sample.joint_velocity_rad_s` 是有符号的仿真关节转速。库按 `rotor_velocity_slowdown_sim` 恢复实际桨转速，计算后按同一比例换回仿真关节指令。
- `thrust_n` 和 `reaction_torque_nm` 沿桨叶局部 +Z 定义。前者作用于桨叶，后者作用于父刚体。侧向阻力和滚转力矩已经在世界坐标系下。输入的世界系桨轴须是单位向量。
- 各电机的参数和旋向由调用方指定。转速和力矩上限沿用上游仅限制上界的行为，允许传入负值。
- 重启仿真时，调用 `reset()` 清零电机滤波和 PID 历史。

## 上游依据

| 实现 | 源文件 | 核对的 Git blob |
| --- | --- | --- |
| 电机模式、载荷和更新顺序 | [RotorS 电机源码](https://github.com/ethz-asl/rotors_simulator/blob/master/rotors_gazebo_plugins/src/gazebo_motor_model.cpp) | `2b4fa14f45e330a1decf53b2b979cb8f1f68042a` |
| 默认参数 | [RotorS 参数头文件](https://github.com/ethz-asl/rotors_simulator/blob/master/rotors_gazebo_plugins/include/rotors_gazebo_plugins/gazebo_motor_model.h) | `e2c6691b7d2d914731be458239647718032adb98` |
| 升降速滤波 | [RotorS FirstOrderFilter](https://github.com/ethz-asl/rotors_simulator/blob/master/rotors_gazebo_plugins/include/rotors_gazebo_plugins/common.h) | `800c9170647c78d0a599af6631782f7a694ba7d3` |
| 位置 PID | [Gazebo Classic PID](https://github.com/gazebosim/gazebo-classic/blob/gazebo11/gazebo/common/PID.cc) | `ba4defcab8fd5b4f7c1f73938168b905b54c9584` |

许可见 [LICENSE](LICENSE)。
