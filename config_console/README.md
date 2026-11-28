# MuJoCo 本地配置台

在 `mujoco_sim` 目录启动服务。

```bash
/usr/bin/python3 config_console/server.py
```

在浏览器打开 `http://127.0.0.1:8765`。端口占用时可追加 `--port 8766`。Ubuntu 24.04 上若缺少 `yaml` 模块，运行 `sudo apt install python3-yaml`。

- **仿真设置**编辑 `rotors_mujoco/model.yaml` 中的启动机型、窗口、频率和执行器话题。
- **机型参数**编辑 `rotors_mujoco/config/` 下的机型 YAML，以及 `rotors_mujoco/model/` 下对应场景的步长。单桨参数留空时继承机型默认值。
- **初始位置和朝向**编辑当前机型的 `robot.xml`，在保存时更新根刚体的 `pos` 和 `quat`。机头取机身参考 site 的 +X，0° 朝世界 +X，90° 朝世界 +Y。
- **导入模型**接收含一个 `scene.xml` 的 Onshape ZIP。先用 UTF-8 解压到临时目录，检查 XML 引用并列出关节、执行器和 site。填写机型名称，选择是否复用同名通道。核对桨序、旋向和推力轴后保存。例如命名为 `good` 时，解压后的文件保存在新目录 `rotors_mujoco/model/good/`，参数写到 `rotors_mujoco/config/good.yaml`。同名目录或配置已存在时需换名。可选将新机型设为启动机型。

按[依赖说明](../依赖.md)用项目脚本编译后，可以在 `mujoco_sim` 下手动启动 ROS2。默认启动从源码的 `model.yaml` 加载所选机型，保存并切换到新机型后重启即可。

```bash
source build/ros2/setup.bash
ros2 launch build/ros2/launch/sim.launch.py
```

界面检查参数类型、通道和资源引用。MuJoCo 对模型动力学和完整 MJCF 的检查在仿真加载时执行。
