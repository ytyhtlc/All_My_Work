# hero_chassis_controller

## Overview

麦克纳姆轮底盘控制器，基于 `ros_control` 的 `EffortJointInterface`。接收 `/cmd_vel`，用逆运动学得到四轮期望转速，四个 `control_toolbox::Pid` 出力矩；用正运动学积分里程计，发布 `/odom` 并广播 `odom -> base_link`。可在底盘坐标系速度模式和全局坐标系速度模式之间切换。

速度先按 `max_vel_*` 限幅，再按 `max_acc_*` 做斜坡。仿真里用 `wasd_teleop` 发速度，Tab 切换坐标系。

**Keywords:** RoboMaster, ROS, ros_control, mecanum

### License

The source code is released under a [BSD 3-Clause license](LICENSE).

**Author: lichen  
Affiliation: DynamicX  
Maintainer: lichen, 2129274677@qq.com**

Tested under [ROS] Noetic on Ubuntu 20.04.

## Installation

### Dependencies

编译（`package.xml` / `CMakeLists.txt`）：

- [ROS](http://wiki.ros.org) Noetic
- [rm_description_for_task](https://github.com/Bluefairy-ljy/rm_description_for_task) (master 分支)
- controller_interface, hardware_interface, pluginlib, control_toolbox, dynamic_reconfigure
- geometry_msgs, nav_msgs, std_msgs, tf2, tf2_ros, tf2_geometry_msgs
- X11（`libx11`，`wasd_teleop` 读键盘）

运行 `run_simulation_and_controller.launch` 时还要有，不写进本包的 `package.xml`：

- controller_manager、joint_state_controller、robot_state_publisher
- gazebo_ros、rviz（底盘模型由 `rm_description_for_task` 拉起）

### Building

    cd ~/catkin_ws/src
    git clone git@github.com:ytyhtlc/hero_chassis_controller_shuang.git
    cd ..
    rosdep install --from-paths src --ignore-src -y
    catkin build
    source devel/setup.bash

用 `catkin build`（catkin-tools），不要用 `catkin_make`。

## Usage

    roslaunch hero_chassis_controller run_simulation_and_controller.launch

可选参数：`paused`（默认 false）、`rviz`（默认 true）。被包含的 `hero.launch` 里 `roller_type` 固定为 `simple`。

这条 launch 会拉起：Gazebo（经 `rm_description_for_task` 的 `hero.launch`）、`controller_spawner`（`hero_chassis_controller` 与 `joint_state_controller`）、`wasd_teleop`、`robot_state_publisher`，以及 `rviz:=true` 时的 RViz。

键盘（`wasd_teleop`，需要 X11 显示）：

- W / S：前后
- A / D：左右
- Q / E：绕竖直轴转
- Tab：切换底盘系 / 全局系，发到 `/chassis_use_global_vel`。切换后要先松开正在按的键才会再动。

速度大小读参数服务器上的 `max_vel_x` / `max_vel_y` / `max_vel_w`。超过 0.3 秒没有新的 `/cmd_vel`，控制器把目标速度清零。

`rqt_reconfigure` 有两层，滑块只改运行中的参数，不会写回 `controllers.yaml`：

- 控制器这一层（`HeroChassis.cfg`）：`max_vel_*`、`max_acc_*`
- 四个子节点 `pid_fl` / `pid_fr` / `pid_bl` / `pid_br`：各轮 PID，由 `control_toolbox::Pid` 自己挂出来

`rqt_plot` 用绝对话题名，例如 `/controller/hero_chassis_controller/fl/des`、`/controller/hero_chassis_controller/fl/act`（`fr`、`bl`、`br` 同样）。

### Single M3508 position test

同一功能包还提供单关节串级控制器
`hero_chassis_controller/SingleJointPositionController`。它使用
`EffortJointInterface`，位置环输出目标速度，速度环输出关节力矩。

单电机硬件配置、URDF 和启动命令位于：

    roslaunch rm_hw single_motor.launch bus:=can0 motor_can_id:=0x201

具体说明见 `rm_hw/test_single/README.md`。

## Config files

* **config/controllers.yaml**  四轮 PID；`use_global_vel`（false=底盘模式，true=全局模式）、`global_frame`；`max_vel_*`、`max_acc_*`。
* **config/single_joint_test.yaml**  单关节位置/速度串级 PID、关节名和角度回绕开关。

## Launch files

* **run_simulation_and_controller.launch:** 加载英雄底盘仿真（`roller_type=simple`），spawn `controller/hero_chassis_controller` 与 `controller/joint_state_controller`，并启动 `wasd_teleop`、`robot_state_publisher` 和可选的 RViz。

## Controller

控制器命名空间是 `/controller/hero_chassis_controller`。下面带 `/` 开头的话题在根命名空间。

### Subscribed Topics

* **`/cmd_vel`** (`geometry_msgs/Twist`)  
  底盘模式：视为 `base_link` 速度。全局模式：视为 `global_frame` 速度，经 TF 转到车体后再做 IK。
* **`/chassis_use_global_vel`** (`std_msgs/Bool`)  
  true 用全局系速度，false 用底盘系。`wasd_teleop` 的 Tab 发这个话题。

### Published Topics

* **`/odom`** (`nav_msgs/Odometry`)  正运动学积分得到的里程计。
* **`fl/des` `fl/act`、`fr/*`、`bl/*`、`br/*`** (`std_msgs/Float64`)  
  在控制器命名空间下。四轮期望/实际角速度。绝对名例如 `/controller/hero_chassis_controller/fl/des`。

### TF

* **`odom` -> `base_link`**

### Parameters

都在 `/controller/hero_chassis_controller` 下，默认值与 `config/controllers.yaml` 一致。

* **`use_global_vel`** (bool, default: false)
* **`global_frame`** (string, default: "odom")
* **`pid_fl` / `pid_fr` / `pid_bl` / `pid_br`**  各轮 `p`、`i`、`d`、`i_clamp`、`antiwindup`。
* **`max_vel_x` / `max_vel_y` / `max_vel_w`** (double, default: 0.6 / 0.6 / 1.2)
* **`max_acc_x` / `max_acc_y` / `max_acc_w`** (double, default: 1.5 / 1.5 / 3.0)

轮距和轮半径在代码里写死，不是参数。

[ROS]: http://www.ros.org
