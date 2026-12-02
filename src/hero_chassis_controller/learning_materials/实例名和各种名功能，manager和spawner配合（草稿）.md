分四块说：**参数怎么读**、**yaml 里那两个名字各干什么**、**和节点名/type/CMake 名的差别**、**力矩接口怎么注册（对着源码）**。

---

## 1. Manager 读参数服务器：不是再用一个「读参服务」

Spawner 调的服务只带 **控制器实例名**，不带 `type` 字符串。

`load_controller` 的请求里就是一个 `name`。Manager 在 gzserver 里进 `loadController(req.name)` 之后，**自己用 C++ 去参数服务器读**，等价于：

```cpp
ros::NodeHandle c_nh(root_nh_, name);  // name = "controller/simple_chassis_controller"
std::string type;
c_nh.getParam("type", type);           // 读 .../type
```

这是 `ros::NodeHandle::getParam`，走 ROS 参数服务器的 XML-RPC，**不是** `controller_manager` 的某个 `GetParam` 服务。

对应你们 yaml：

```yaml
controller:
  simple_chassis_controller:
    type: simple_chassis_controller/SimpleChassisController
```

launch `rosparam load` 之后参数树上是：

- `/controller/simple_chassis_controller/type` → 插件类字符串  
- 以后 PID 会在同一命名空间下，例如 `/controller/hero_chassis_controller/pid_fl/p`

所以：

| 通道                   | 传什么                                                      |
| ---------------------- | ----------------------------------------------------------- |
| 服务 `load_controller` | 只传实例名 `controller/simple_chassis_controller`           |
| 参数服务器 `getParam`  | 用该名字当命名空间，再读 `type`（以及 yaml 里同级的其它键） |

`init` 里的 `controller_nh` 就是这个 `c_nh`。读 yaml 增益用它，不是再用一次 load 服务。

---

## 2. 「字符串」其实是两种，别混

Spawner 的 `args` 和 yaml **第一层键** 对上的，是 **实例名**（manager 户口本上的 id）：

- `controller/simple_chassis_controller`
- `controller/joint_state_controller`

yaml 里每个实例下面的 **`type`** 才是 pluginlib 的类名：

- `simple_chassis_controller/SimpleChassisController`
- `joint_state_controller/JointStateController`

实例名 **不是** 磁盘上的可执行文件名，也 **不是** 四个关节名。

在整个周期里实例名的作用：

| 时机                        | 干什么                                                       |
| --------------------------- | ------------------------------------------------------------ |
| load                        | 当参数命名空间；去读 `type`；作为 `controllers_lists_` 里 `info.name` |
| start/stop                  | `switch_controller` 的列表里填的就是它                       |
| `update`                    | manager 按「正在 RUNNING 的实例」调各自的 `update`，**不再查 type** |
| unload / `list_controllers` | 仍用这个名字                                                 |
| 你的 PID yaml               | 挂在这个名字下面                                             |

`type` 只用在 **load 那一次**：pluginlib `createInstance(type)`。之后周期循环认的是实例指针，不是再解析 type。

---

## 3. 和节点名 / type / CMake 目标名的区别

| 名字                    | 是什么               | 本包里的例子                                                 | 干什么                                             |
| ----------------------- | -------------------- | ------------------------------------------------------------ | -------------------------------------------------- |
| **实例名**              | 参数树上的控制器户口 | `controller/simple_chassis_controller`                       | load/start/stop/`update` 列表；yaml 根             |
| **type**                | pluginlib 类字符串   | `simple_chassis_controller/SimpleChassisController`          | **只在 load 时** 找 `.so` 里的类                   |
| **CMake 目标 / 库文件** | 编出来的 `.so`       | `add_library(simple_chassis_controller)` → `libsimple_chassis_controller.so` | 磁盘上的代码；plugins.xml 的 `library path` 对上它 |
| **节点名**              | ROS 图上的进程名     | spawner 的 `name="controller_spawner"`                       | 一个 Python 节点；**不是**控制器实例               |
| **关节名**              | URDF joint           | `left_front_wheel_joint`                                     | `getHandle` 用；和上面四套都无关                   |

普通 ROS 节点：`type` 往往是包里的可执行文件，`name` 是图上节点名。  
ros_control：**没有**为每个控制器起一个进程。`type` 找的是 **库里的 C++ 类**，实例名只是 manager 内部的一张表 + 参数命名空间。所以不能 `rosrun simple_chassis_controller xxx` 当控制器跑。

---

## 4. `switch_controller`：是的，也是服务

Spawner 做两件事（都是服务，都在 gzserver 的 manager 上）：

1. 对每个 args 名字：`load_controller(name)` → `new` + `init`，状态一般是 **initialized / stopped**，此时 **还不进** `update`。  
2. 若没加 `--stopped`：再调 **`switch_controller`**，`start_controllers=已 load 的名字列表`，把它们切成 **RUNNING**。之后每个世界步才会调这些实例的 `update`。

关 launch 时 spawner 的 shutdown 会再调 `switch_controller`（stop）和 `unload_controller`。  
所以：**load ≠ 开始控制；start 才进周期。** 你笔记里「switch 后 RUNNING，spawner 自己 spin，不进 update」是对的。

---

## 5. 力矩接口怎么注册（代码在仿真插件里，不在 simple 包）

发生在 **spawn 之后、spawner load 之前**。本包 `init` 只是 `getHandle`，登记工作已经做完。

### 流程

```
URDF <transmission> 写明关节名 + EffortJointInterface
        ↓ spawn，gzserver Load gazebo_ros_control
解析 URDF → TransmissionInfo 列表
        ↓ DefaultRobotHWSim::initSim()
每个 transmission：
  分配 double 数组：position/velocity/effort、effort_command
  JointStateHandle(名字, 指向这些 double)
  JointHandle(状态句柄, &effort_command[j])
  ej_interface_.registerHandle(joint_handle)
        ↓
registerInterface(&ej_interface_) 挂到 RobotHW
        ↓
ControllerManager(robot_hw) 以后 get<EffortJointInterface>()
        ↓
你的 init：effort_joint_interface->getHandle("left_front_wheel_joint")
```

### 关键实现（`default_robot_hw_sim.cpp` 的 `initSim`）

对每个 URDF transmission（麦轮四个轮各有一份）：

1. 关节名来自 `transmissions[j].joints_[0].name_`（即 `left_front_wheel_joint` 等）。  
2. 看 `<hardwareInterface>` 是否为 `hardware_interface/EffortJointInterface`。  
3. 登记状态：

```cpp
js_interface_.registerHandle(JointStateHandle(
    joint_names_[j],
    &joint_position_[j], &joint_velocity_[j], &joint_effort_[j]));
```

4. 命令句柄指向 **力矩命令那一格**，再登记到 Effort 接口：

```cpp
joint_handle = JointHandle(js_interface_.getHandle(joint_names_[j]),
                           &joint_effort_command_[j]);
ej_interface_.registerHandle(joint_handle);
```

`JointHandle::setCommand` 就是 `*cmd_ = command`（头文件里一行），写的是这块 `double`。

5. 用 Gazebo 关节名 `parent_model->GetJoint(joint_names_[j])` 存进 `sim_joints_`。  
6. 循环结束后：

```cpp
registerInterface(&js_interface_);
registerInterface(&ej_interface_);
// 还有 position/velocity 接口，本题用不到
```

`registerInterface` 按 **C++ 类型名** 把接口指针存进 `RobotHW` 的 map。之后 `Controller<EffortJointInterface>` 通过 `robot_hw->get<EffortJointInterface>()` 拿到 `ej_interface_`，再 `getHandle("left_front_wheel_joint")` 按 **字符串** 在 `HardwareResourceManager` 的 map 里找。

### 每个仿真步（和 setCommand 怎么进物理）

- `readSim`：Gazebo `GetVelocity` / 位置 → 写进 `joint_velocity_[j]` 等，你的 `getVelocity()` 读的就是这些。  
- `manager.update()` → 你的 `update` → `setCommand(τ)` 写 `joint_effort_command_[j]`。  
- `writeSim`：`sim_joints_[j]->SetForce(0, joint_effort_command_[j])`。

登记发生在 `initSim` **一次**；周期里不再 register，只读写那些 `double` 和 Gazebo joint。

---

## 串成一句

Spawner **用服务** 把 **实例名** 交给 manager；manager **用 getParam** 在该名字下读 **type**，pluginlib load 类并 `init`；再 **用服务** `switch_controller` 让实例进入 `update`。力矩接口是 spawn 时仿真插件按 URDF transmission **registerHandle** 好的；你的 cpp 只按关节名把已经登记的句柄拿来用。



服务拿到的实例名 **不是** 从 yaml 里自动抠出来的，是 launch 里 **手写进 spawner 的 args**。yaml 只负责把同名节点挂到参数树上。两边必须对得上。

你们 launch 是这样写的：

```xml
<rosparam file=".../controllers.yaml" command="load"/>
<node name="controller_spawner" pkg="controller_manager" type="spawner"
      args="controller/simple_chassis_controller
            controller/joint_state_controller"/>
```

yaml 是这样：

```yaml
controller:
  simple_chassis_controller:
    type: simple_chassis_controller/SimpleChassisController
  joint_state_controller:
    type: joint_state_controller/JointStateController
```

两条线：

1. `rosparam load` 把 yaml 键变成参数  
   `/controller/simple_chassis_controller/type` 等。**这时还没调任何 controller_manager 服务。**
2. spawner 把 **args 里那两个字符串** 原样塞进 `load_controller` 请求的 `name`。服务本身不读 yaml、也不扫参数树。

Manager 收到 `name` 之后，才去读 `/<name>/type`。所以 args 必须和 yaml 键拼出来的路径一致。args 写成别的名字，服务照样会发，但 `getParam("type")` 失败。

---

**包和类都对，不是二选一。**

`controller_manager` 是 ROS **包**。包里面既有 **C++ 类** `controller_manager::ControllerManager`，也有 Python 脚本 `spawner`。

| 写法                       | 指什么                                                       |
| -------------------------- | ------------------------------------------------------------ |
| `pkg="controller_manager"` | 这个 ROS 包                                                  |
| `type="spawner"`           | 包里的 Python 节点（调服务的客户端）                         |
| `ControllerManager`        | 包里的 C++ 类；对象活在 **gzserver** 里，真正 `advertiseService`、`getParam`、`new` 插件 |

笔记里「controller_manager 和 pluginlib 是两个包」说的是 **找 .so 时** 用的两个 ROS 包：manager 调 `pluginlib::ClassLoader`，pluginlib 再按各包 `package.xml` 的 `<export>` 去找 `plugins.xml`。

同一句话里可以同时成立：

- `controller_manager` **包** 提供服务名、spawner、C++ 库  
- `ControllerManager` **类** 是 gzserver 里那个干活的对象  

`pluginlib` 同理：它是包，里面有 `ClassLoader` 这个类。