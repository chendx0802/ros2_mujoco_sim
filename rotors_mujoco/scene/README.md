# 外部环境场景目录 (`rotors_mujoco/scene/`)

将独立的环境 MJCF 场景文件（`.xml`）放在本目录或子目录中即可被本地配置台（`config_console/server.py`）自动扫描。

## 编写约定

- 场景文件仅包含环境物体（如黑板、墙体、按钮架、障碍物等），无需重复定义地面 `floor`、天空盒或无人机模型。
- 场景会通过 MuJoCo `mjs_attach` 挂载到世界系下位于 `(pos, rpy_deg)` 的参考系中，并自动添加 `env_` 名称前缀，避免与机型 XML 命名冲突。
- 场景内定义的 `<site name="xxx"/>` 在 ROS 2 仿真节点启动时会自动发布其世界系位姿至 `/robot_sim/scene/xxx/pose`。
- 若场景包含外部网格或纹理资源，可放在子目录中（例如 `scene/my_room/my_room.xml` + `scene/my_room/assets/`），XML 内直接使用相对路径即可。
