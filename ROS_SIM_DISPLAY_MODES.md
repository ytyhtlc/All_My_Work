# ROS 仿真显示模式记录

记录时间：2026-11-06

## 原配置快照

修改前的 `run_ros_sim_gui.sh`：

- SHA-256：`1983532e2776a4adeb2f50fbdd82459dda1106a5d099aa41366b9d8bd2cb923d`
- 显示：`Xvfb :2`，分辨率 `1440x900x24`
- 窗口管理：`openbox`
- 远程查看：`x11vnc :2` -> `websockify 127.0.0.1:6080` -> Edge/noVNC
- 渲染：`LIBGL_ALWAYS_SOFTWARE=1`、`MESA_LOADER_DRIVER_OVERRIDE=llvmpipe`
- 容器：`ros-noetic`，已挂载 `/dev/dri` 与 `/tmp/.X11-unix`
- 相关服务：`ros-xvfb.service`、`ros-x11wm.service`、`ros-x11vnc.service`、`ros-novnc.service`、`ros-vnc-view.service`

## 当前启动模式

容器内直接执行项目原本的 `roslaunch` 命令时，默认使用真实桌面 `:0`：

```bash
roslaunch hero_chassis_controller run_simulation_and_controller.launch
```

该模式不会打开 noVNC。2026-11-06 已通过 `xwininfo` 验证 RViz 窗口位于
`:0`，并带有 Mutter 的 `mutter-x11-frames` 父窗口，因此是实际桌面窗口，
不是只存在于独立 X server 内部。

为了让 `:0` 的 Xwayland 恢复硬件 GLAMOR，已移除
`XWAYLAND_NO_GLAMOR=1`，并改用干净的 Mesa shader cache：

```text
MESA_SHADER_CACHE_DIR=/home/lichen/.cache/mesa_shader_cache_ros-sim
```

该环境配置只在图形会话启动时读取，所以修改后必须注销重新登录或重启一次。
在重启前，直接 `roslaunch` 也会正常显示在桌面，但仍使用软件渲染。

显式回退到原来的软件 `:2`：

```bash
ROS_SIM_DISPLAY_MODE=isolated roslaunch hero_chassis_controller run_simulation_and_controller.launch
```

项目辅助脚本 `./run_ros_sim_gui.sh` 默认仍使用 `isolated` 的 `:2` 显示和
noVNC 后端，但不会自动打开查看窗口：

```bash
./run_ros_sim_gui.sh
```

需要查看 `:2` 时手动打开：

```bash
systemctl --user start ros-vnc-view.service
```

查看窗口已改为关闭后不会重启；`roslaunch` 包装脚本也不会再通过
`ros-sim-view.request` 自动触发查看器。noVNC 后端地址仍为：

```text
http://127.0.0.1:6080/vnc.html
```

临时使用现有桌面 `:0`：

```bash
ROS_SIM_DISPLAY_MODE=desktop ./run_ros_sim_gui.sh
```

`desktop` 模式已在 2026-11-06 测试：RViz 可通过 `:0` 正常启动和显示。

可选的独立硬件加速 Xwayland（实验性）：

```bash
ROS_SIM_DISPLAY_MODE=hardware ./run_ros_sim_gui.sh
```

`hardware` 模式会：

- 在 `:3` 启动新的 Xwayland，不接管 GNOME 当前使用的 `:0`
- 使用 Intel Iris Xe 硬件 OpenGL
- 使用独立缓存 `~/.cache/mesa_shader_cache_ros-sim`
- 正常退出时自动关闭该模式启动的 Xwayland 和 openbox
- 不经过原有的 `:2 + noVNC` 窗口

## 已知限制

当前已经运行的 GNOME 会话仍带着旧的 `XWAYLAND_NO_GLAMOR=1` 环境，注销
重新登录后才能使用新的 `:0` 硬件配置。旧环境配置备份在
`~/.config/environment.d/90-ros-xwayland.conf.bak-20261106`。

## 硬件 Xwayland 崩溃分析（2026-11-06）

出问题的对象是 Xwayland 的 GLAMOR/Mesa 渲染路径，不是 RViz 插件或 Gazebo。

- 系统：Ubuntu 26.04.1
- 内核：`7.0.0-42-generic`
- Xwayland：`2:24.1.10-1`
- Mesa：`26.0.8-1ubuntu0.3`
- 2026-10-14 的系统升级把 Mesa 从 `25.2.8` 升到 `26.0.8`，并把 Xwayland 从 `23.2.6` 升到 `24.1.10`
- 崩溃位于 `libgallium` 内的 GLAMOR/shader 路径，表现为 `SIGBUS`；内核日志没有 i915 GPU reset 或 hang

验证结果：

- 默认的 `~/.cache/mesa_shader_cache`：硬件 Xwayland 启动后，RViz 一创建 GL 窗口，Xwayland 随即崩溃
- `MESA_SHADER_CACHE_DISABLE=true`：同一硬件 Xwayland 和 RViz 连续运行超过 50 秒，RViz CPU 约 20%
- 使用全新的 `MESA_SHADER_CACHE_DIR`，但保留缓存功能：同样稳定，新目录会正常生成 shader cache

因此根因高度确定为：升级前生成的旧 Mesa shader cache 与 Mesa 26 不兼容，Xwayland 读取后进入错误的 GLSL/shader 数据结构并触发 SIGBUS。

旧缓存已经于 2026-11-06 改名备份，而不是删除：

```bash
mv ~/.cache/mesa_shader_cache ~/.cache/mesa_shader_cache.bak-20261106
```

备份位于 `~/.cache/mesa_shader_cache.bak-20261106`，约 26 MB。

## 完整链路测试（2026-11-06）

完整测试使用 `ROS_SIM_DISPLAY_MODE=hardware`，并验证了：

- Xwayland、Openbox、Gazebo、控制器、robot_state_publisher 和 RViz 均成功启动
- RViz 窗口创建在硬件显示 `:3`
- Xwayland 无 GLAMOR fallback 或 SIGBUS
- 稳定运行时 RViz 约 10% CPU，Xwayland 约 2–4% CPU
- 新 shader cache 正常生成，约 2.2 MB
- 对 `run_ros_sim_gui.sh` 执行 Ctrl-C 后，ROS 节点、Xwayland 和 `:3` socket 均被清理

测试期间发现，并行测试时必须同时隔离 `ROS_MASTER_URI` 和 `GAZEBO_MASTER_URI`，否则两个 Gazebo 实例仍可能互相影响。脚本现在会把这两个地址传入容器，默认值分别为 11311 和 11345。

## 回退

如果 `desktop` 或 `hardware` 模式有问题，直接去掉环境变量即可：

```bash
./run_ros_sim_gui.sh
```

也可以显式指定：

```bash
ROS_SIM_DISPLAY_MODE=isolated ./run_ros_sim_gui.sh
```

这两种方式都会继续使用现有 `:2 + noVNC` 链路，不修改系统显示服务配置文件。
