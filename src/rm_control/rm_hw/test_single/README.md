# 单 M3508 串级位置控制

该测试只创建一个执行器和一个关节：

```text
C620/M3508 -> test_wheel_motor -> SimpleTransmission
           -> test_wheel_joint -> SingleJointPositionController
```

控制结构：

```text
位置误差 -> 位置 PID -> 目标速度
速度误差 -> 速度 PID -> 关节力矩
```

温度、halt、通信超时和 CAN raw 限幅继续由 `rm_hw/CanBus` 处理。

## 启动

默认使用 `can0`、CAN ID `0x201`：

```bash
roslaunch rm_hw single_motor.launch
```

切换 C620 ID：

```bash
roslaunch rm_hw single_motor.launch motor_can_id:=0x202
```

切换物理 CAN 接口：

```bash
roslaunch rm_hw single_motor.launch bus:=can1
```

若关节转动方向与期望相反，将减速比改为负值：

```bash
roslaunch rm_hw single_motor.launch mechanical_reduction:=-19.2032
```

## 发送位置命令

目标位置单位为关节输出轴角度 `rad`：

```bash
rostopic pub -1 /controller/single_joint_position_controller/command \
  std_msgs/Float64 "data: 0.5"
```

控制器启动时会把目标位置初始化为当前关节角，因此不会直接跳向零点。

## 调试话题

```text
/controller/single_joint_position_controller/position_error
/controller/single_joint_position_controller/target_velocity
/controller/single_joint_position_controller/velocity_error
/controller/single_joint_position_controller/effort_command
```

可同时观察 `/joint_states` 中的实际位置、速度和力矩。
