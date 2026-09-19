# hero_chassis_controller 全项目学习复盘与对话问答（草稿）

> **文档状态：** 草稿。目的是把一次 Cursor 对话里问过的语法/机制问题，和当前 `hero_chassis_controller` 工程的完整实现，尽量原样堆进一份可检索的回顾稿，方便后续丢给 agent 再整理、拆章、纠错、补图。  
> **不要把本文当成最终题解。** 同目录上级已有分阶段题解：`第一部分`～`第四部分`、`知识解析（草稿）`、`（核心代码编写解析）（草稿）`。本文侧重「对话里卡住的点 + 当前代码全景」。  
> **工程根：** `/home/lichen/DX_test/catkin_test`  
> **包路径：** `src/hero_chassis_controller`  
> **对话日期跨度：** 2026-09-09 起，本文落稿约 2026-09-16。  
> **公式约定：** 全文公式一律用代码块/纯文本，避免 LaTeX 未渲染。坐标系：ROS 车体 `x` 向前、`y` 向左、`z` 向上；正角速度绕 `z` 逆时针。

---

## 0. 给后续 agent 的处理说明书

后续 agent 读本文时请按下面做，不要一上来改用户代码，除非用户明确要求。

1. 本文是**学习复盘草稿**，混有：对话问答原文要点、当前源码快照说明、题意对照、排错记录、个别笔误（注释里的 `bask_link` 等）。
2. 上游正式分章在：
   - `/home/lichen/DX_test/推进资料/题解资料/第一部分-建包订阅IK开环力矩.md`
   - `/home/lichen/DX_test/推进资料/题解资料/第二部分-四轮转速PID调参.md`
   - `/home/lichen/DX_test/推进资料/题解资料/第三部分-FK里程计odom与TF.md`
   - `/home/lichen/DX_test/推进资料/题解资料/第四部分-全局速度模式TF.md`
3. 当前可运行实现以这两个文件为准：
   - `src/hero_chassis_controller/include/hero_chassis_controller/hero_chassis_controller.h`
   - `src/hero_chassis_controller/src/hero_chassis_controller.cpp`
4. 建议后续产出：按「语法 FAQ / 运动学 / 插件加载 / PID / odom-TF / 全局速度 / teleop / 排错手册」拆成多篇短文；公式继续用纯文本；不要把对话语气写进正式题解。
5. 已知可清理但不在本草稿任务范围内的小问题（仅记录）：
   - 注释拼写 `bask_link` → 应为 `base_link`
   - `tf_listener_.reset((new tf2_ros::TransformListener(tf_buffer_)));` 多了一层括号
   - `wasd_teleop.cpp` 重复 `#include <std_msgs/Bool.h>`
   - 命名空间结束花括号缩进不齐
   - 头文件注释 `rgt` 应为 `rqt`
6. 几何常数（与 URDF / 题解一致）：
   - 轮半径 `r = 0.07625` m（代码成员默认 `wheel_radius_{0.07625}`）
   - 半轴距 `lx_ = ly_ = 0.2` m
   - `R = lx_ + ly_ = 0.4` m
   - 关节名：`left_front_wheel_joint` / `right_front_wheel_joint` / `left_back_wheel_joint` / `right_back_wheel_joint`

---

## 1. 项目现在是什么

麦克纳姆轮（X 型）底盘控制器，类型是 **ros_control 插件库**，不是带 `main`+`spin` 的普通节点。跑在 **gzserver 进程**里：Gazebo 的 `gazebo_ros_control` 提供 `EffortJointInterface`，`controller_manager` 按仿真周期调用 `init` / `starting` / `update`。

当前能力（2026-09-16 代码）：

1. 订阅 `/cmd_vel`（`geometry_msgs/Twist`），超时 0.3 s 清零。
2. 可选：把指令当作 `odom`（或 `global_frame`）下的速度，用 TF 转到 `base_link` 再进 IK。
3. 速度限幅 + 加速度斜坡（slew）。
4. 麦轮逆运动学 → 四轮期望角速度。
5. 四个 `control_toolbox::Pid` 把转速误差变成力矩，`setCommand`。
6. 正运动学从四轮实测转速还原车体速度，积分 `x_, y_, th_`，发 `/odom`，广播 `odom → base_link`，发 `/chassis_path`。
7. 四轮 des/act 用 `std_msgs/Float64` 发到控制器私有话题，给 `rqt_plot`。
8. `dynamic_reconfigure` 在线改 max_vel / max_acc。
9. 独立节点 `wasd_teleop`：X11 读键盘，发 `/cmd_vel` 和 `/chassis_use_global_vel`。

对照模板：`simple_chassis_controller` 只是每 2 秒换开环力矩的状态机，**不要把那套抄进 hero 包**。hero 的骨架（Effort 接口、四个 JointHandle、pluginlib）来自它，控制逻辑完全自己写。

---

## 2. 仓库与文件地图

工作空间：`/home/lichen/DX_test/catkin_test`（catkin_tools）。相关包：

| 包 | 作用 |
|---|---|
| `hero_chassis_controller` | 本题控制器 + wasd 键盘 |
| `rm_description` | 英雄 URDF / Gazebo / `hero.launch` |
| `simple_chassis_controller` | 官方模板，开环力矩 demo |
| `rm_template` | 普通节点包目录习惯，不是控制器插件模板 |

`hero_chassis_controller` 关键文件：

```text
src/hero_chassis_controller/
  include/hero_chassis_controller/hero_chassis_controller.h
  src/hero_chassis_controller.cpp          # 插件主体
  src/wasd_teleop.cpp                      # 键盘节点
  cfg/HeroChassis.cfg                      # dynamic_reconfigure 生成 HeroChassisConfig
  config/controllers.yaml                  # 插件类型、PID、全局模式、限幅
  launch/run_simulation_and_controller.launch
  hero_chassis_controller_plugins.xml
  CMakeLists.txt
  package.xml
  README.md
```

启动链（launch）：

1. `include rm_description/launch/hero.launch`（`load_chassis=true`，`roller_type=realistic`，`paused=true`）
2. `<rosparam file="controllers.yaml" command="load"/>`
3. `controller_manager/spawner` 加载：
   - `controller/hero_chassis_controller`
   - `controller/joint_state_controller`
4. 节点 `wasd_teleop`

yaml 最外层键是 `controller:`，所以控制器私有命名空间是：

```text
/controller/hero_chassis_controller
```

`controller_nh` 就绑在这上面。`root_nh` 通常是 `/`。

---

## 3. 对话时间线（按提问顺序）

这一节是「当时卡住什么、结论是什么」。后文各章会把同一知识点写得更全。

### 3.1 头文件绿波浪线：可能未使用的 `#include`

文件：`hero_chassis_controller.h` 早期版本。

```cpp
#include <geometry_msgs/Twist.h>   // 第 6 行，告警
#include <ros/ros.h>               // 有时也被画绿
```

- 绿色波浪线 = IDE/clangd **警告**，不是编译失败。
- 当时类声明里还没有 `Twist` 成员/回调，`.cpp` 也没用，所以 `Twist.h` 被判 unused。
- `ros/ros.h` 可能被标冗余，是因为 `ros::NodeHandle` / `ros::Time` 已由 `controller_interface/controller.h` **间接**带入。检查器按「本文件自己真正需要的头」算。
- 后来加了 `cmdVelCallback(const geometry_msgs::Twist::ConstPtr &)`，`Twist.h` 变成必要。
- **结论：** include-cleaner / unused include，不是链接错误。提前写进头文件可以，等真正用到告警会消失。

### 3.2 `class ROSCPP_DECL Subscriber` 是两个类吗？是定义类同时创建对象吗？

截图来自 ROS 源码 `ros::Subscriber`。

```cpp
class ROSCPP_DECL Subscriber
{
  ...
};
```

- **一个类**，类名只有 `Subscriber`。
- `ROSCPP_DECL` 是宏：Linux 上常是 visibility 属性，Windows 上是 `__declspec(dllexport/dllimport)`。预处理后不是第二个标识符。
- 「定义类同时创建对象」的写法是类体后面跟变量名：`class Foo { ... } obj;`。这里是 `};` 结束，没有对象名。

用户自己的成员是：

```cpp
ros::Subscriber cmd_vel_sub_;
```

类型 `ros::Subscriber`，变量名 `cmd_vel_sub_`（不是 `cmd`）。这只是**声明成员**。默认构造出来的是空订阅者；真正订话题要等 `NodeHandle::subscribe` 的返回值赋进去。

### 3.3 `subscribe` 赋值在干什么？`geometry_msgs::Twist::ConstPtr` 两组 `::` 是什么？

```cpp
cmd_vel_sub_ = root_nh.subscribe(
    "/cmd_vel", 1, &HeroChassisController::cmdVelCallback, this);
```

是赋值。右边 `subscribe(...)` 向 ROS 注册订阅，返回已经绑好话题/队列/回调的 `Subscriber` 对象，赋给成员后订阅生命周期跟控制器对象走。

四个实参：

| 实参 | 含义 |
|---|---|
| `"/cmd_vel"` | 话题名。开头 `/` = 绝对名，不跟当前 NodeHandle 命名空间拼接 |
| `1` | 队列长度 1，新消息挤掉旧的 |
| `&HeroChassisController::cmdVelCallback` | 成员函数指针（编译期地址，不是字符串函数名） |
| `this` | 调哪一个对象上的这个函数 |

回调形参：

```cpp
void cmdVelCallback(const geometry_msgs::Twist::ConstPtr &msg)
```

两组 `::` 都是作用域解析：

```text
geometry_msgs          → 命名空间（消息包）
    :: Twist           → 消息类型，是 struct/class，不是命名空间，也不是对象
        :: ConstPtr    → Twist 内部的类型别名
```

`ConstPtr` 在 ROS1 里大致是 `boost::shared_ptr<const geometry_msgs::Twist>`。形参性质：

- 名字：`msg`
- `const ... &`：按常量引用传智能指针
- 指向只读 Twist，所以用 `msg->linear.x`，不能改消息内容

回调体当时（以及现在）把三个量写入成员：

```cpp
vx_ = msg->linear.x;
vy_ = msg->linear.y;
wz_ = msg->angular.z;
```

`ROS_INFO_THROTTLE(1.0, ...)`：最多每秒打一次，避免刷屏。

### 3.4 四轮速度为什么用角速度叉乘？计算规则是什么？

刚体上任意一点：

```text
v_i = v_c + ω × r
```

- `v_c = (v_x, v_y, 0)` 车心平移，四轮相同
- `ω   = (0, 0, Ω)` 只绕竖直轴，对应 `wz_`
- `r   = (x, y, 0)` 该轮相对车心

叉乘是因为转动产生的线速度既垂直转轴也垂直半径。平面展开：

```text
        | i   j   k |
ω × r = | 0   0   Ω | = (-Ω y,  Ω x,  0)
        | x   y   0 |

v_ix = v_x - Ω * y
v_iy = v_y + Ω * x
```

正 Ω（逆时针）：左边往后、右边往前、前面向左、后面向右。

四轮坐标（前 +Lx，后 -Lx，左 +Ly，右 -Ly）：

```text
FL  (+L_x, +L_y)    vFLx = v_x - Ω L_y     vFLy = v_y + Ω L_x
FR  (+L_x, -L_y)    vFRx = v_x + Ω L_y     vFRy = v_y + Ω L_x
BL  (-L_x, +L_y)    vBLx = v_x - Ω L_y     vBLy = v_y - Ω L_x
BR  (-L_x, -L_y)    vBRx = v_x + Ω L_y     vBRy = v_y - Ω L_x
```

**注意：** 到这一步是轮心平面速度矢量，还不是电机转速。麦轮还要把这个速度投到滚子/轮缘约束上，再除以轮半径。工程里用的 X 型简化式见第 7 章，不再逐步投投影，而是直接：

```text
w_fl = (vx - vy - R * wz) / r
w_fr = (vx + vy + R * wz) / r
w_bl = (vx + vy - R * wz) / r
w_br = (vx - vy + R * wz) / r
```

其中 `R = lx + ly`。对话里第一次公式渲染失败（LaTeX 源码直接显示），第二次改成纯文本 + 配图。

### 3.5 gzserver 怎么调用类内回调？它怎么知道函数名？

**gzserver 不知道、也不查找字符串 `cmdVelCallback`。** 两段机制不要混。

**第一段：控制器怎么进 gzserver**

- `gazebo_ros_control` 跑在 gzserver 里。
- yaml：`type: hero_chassis_controller/HeroChassisController`
- pluginlib 对照 `hero_chassis_controller_plugins.xml`，加载 `libhero_chassis_controller.so`，构造对象。
- cpp 末尾：

```cpp
PLUGINLIB_EXPORT_CLASS(hero_chassis_controller::HeroChassisController,
                       controller_interface::ControllerBase)
```

- manager 保证调用的是 `init` / `starting` / `update`，仍然不知道回调叫什么。

**第二段：回调是 init 里自己注册的**

```cpp
cmd_vel_sub_ = root_nh.subscribe(
    "/cmd_vel", 1, &HeroChassisController::cmdVelCallback, this);
```

ROS 存的是「话题 + 函数指针 + this」。别的节点（键盘、`rostopic pub`）发 `/cmd_vel` → 消息进 gzserver 里这个订阅者 → 回调队列用当时存的地址调用 `this->cmdVelCallback(msg)` → 写 `vx_/vy_/wz_` → 同一进程下一拍 `update()` 用这三个量做 IK/PID。

改函数名只要 `subscribe` 写成同一个函数即可。不写 `subscribe`，Gazebo 永远不会进这个回调。

`cmdVelCallback` 和 `update` 都在 gzserver 里跑，触发源不同：前者 ROS 话题，后者仿真步进。

### 3.6 launch 报 `cannot marshal None unless allow_none is enabled`

现象：`roscore`/`rosout` 刚起，加载参数失败，整个 launch 退出。堆栈在 `roslaunch` → XML-RPC `dump_nil`。

原因：**yaml 花括号映射里，冒号后面必须有空格。** 当时：

```yaml
pid_fl: {p:0.5, i:0.0, d:0.0, i_clamp: 2.0}   # 坏
pid_fr: { p: 0.5, i: 0.0, d: 0.0, i_clamp: 2.0 }  # 好
```

`{p:0.5}` 被解析成键名 `"p:0.5"`、值 `None`。参数服务器走 XML-RPC，不能 marshal `None`。

`last param was [/controller/joint_state_controller/publish_rate=50]` **不是出错的那个参数**，只是这批参数列表里排在最后的一个。真正的 None 来自 `pid_fl`。

这是 yaml 格式问题，不是 C++、也不是 gzserver。当前文件已改成带空格，且 P 增益已调到 100 量级。

### 3.7 `rqt_reconfigure: 未找到命令`，但 apt 说已经是最新版

`sudo apt install ros-noetic-rqt-reconfigure` 成功，只说明 **deb 包在**。可执行文件实际在：

```text
/opt/ros/noetic/lib/rqt_reconfigure/rqt_reconfigure
```

**不在** `/opt/ros/noetic/bin/`，所以即使 `source /opt/ros/noetic/setup.bash`，直接敲 `rqt_reconfigure` 仍可能 command not found。`rqt`、`rosrun` 才在 PATH。

正确用法：

```bash
source /opt/ros/noetic/setup.bash
# 以及工作空间
source /home/lichen/DX_test/catkin_test/devel/setup.bash

rosrun rqt_reconfigure rqt_reconfigure
# 或
rqt
# Plugins → Configuration → Dynamic Reconfigure
```

截图终端是 `~$` 普通 shell，若没 source ROS，连 `rosrun` 也没有。`sudo apt` 不依赖 ROS 环境。

打开之后还要 **仿真和控制器已经在跑**。`control_toolbox::Pid::init()` 会挂 PID 的动态调参；另外本包 `HeroChassis.cfg` 还挂了限幅斜坡。控制器没起来时窗口是空的。PID 在 `/controller/hero_chassis_controller/pid_fl` 等命名空间。

画曲线：`rqt_plot` 看控制器私有话题 `fl/des`、`fl/act` 等（完整名见第 9 章）。

---

## 4. C++ / ROS 语法备忘（对话中出现过的）

### 4.1 控制器类继承

```cpp
class HeroChassisController
    : public controller_interface::Controller<hardware_interface::EffortJointInterface>
```

- 这是**一个类**，后面是基类。
- 模板参数 `EffortJointInterface`：硬件接口类型，读速度、写力矩。
- `override`：`init` / `update` / `starting` 覆盖基类虚函数，由 manager 调。

早期头文件里的：

```cpp
HeroChassisController() = default;
~HeroChassisController() override = default;
```

`= default` 让编译器生成默认构造/析构，不是「再定义一个类」。

### 4.2 成员默认初值（C++11）

```cpp
double vx_{0.0};
double wheel_radius_{0.07625};
bool use_global_vel_{false};
std::string global_frame_{"odom"};
```

花括号是在**声明时**给成员默认值，不是函数调用。

### 4.3 成员函数指针与 `this`

普通函数指针：`&freeFunction`  
成员函数必须绑实例：`&Class::method` + `this`。

ROS 还有 `boost::bind` 用于 dynamic_reconfigure：

```cpp
dyn_server_->setCallback(
    boost::bind(&HeroChassisController::dynReconfigCb, this, _1, _2));
```

`_1 _2` 是占位符，对应 `(config, level)`。

### 4.4 `root_nh` vs `controller_nh`

二者都是 `ros::NodeHandle` **对象**，不是命名空间关键字。差别是窗口后面贴的前缀：

| 句柄 | 典型命名空间 | 适合 |
|---|---|---|
| `root_nh` | `/` | 全局话题：`/cmd_vel` `/odom` `/chassis_path` `/chassis_use_global_vel` |
| `controller_nh` | `/controller/hero_chassis_controller` | yaml 参数、PID、des/act、dynamic_reconfigure |

话题名规则：

| 写法 | 用 root_nh | 用 controller_nh |
|---|---|---|
| `"/cmd_vel"` | `/cmd_vel` | 仍是 `/cmd_vel`（绝对名） |
| `"cmd_vel"` | `/cmd_vel` | `/controller/hero_chassis_controller/cmd_vel`（错） |

des/act 用相对名是故意的：

```cpp
controller_nh.advertise<std_msgs::Float64>("fl/des", 1);
```

实际话题：`/controller/hero_chassis_controller/fl/des`。

### 4.5 `(void)time;` 一类写法

告诉编译器「这个参数故意不用」，避免 `-Werror` 下 unused-parameter。后来 `update` 里用了 `time` 做 odom/tf 时间戳，那段 `(void)time` 已去掉；`starting` 里仍有 `(void)time`。

### 4.6 头文件守卫

```cpp
#ifndef HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H
#define HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H
...
#endif
```

防止同一翻译单元重复包含。宏名习惯用路径大写。

### 4.7 pluginlib 三件套必须一致

| 位置 | 字符串 |
|---|---|
| yaml `type` | `hero_chassis_controller/HeroChassisController` |
| plugins.xml `class name` | 同上 |
| plugins.xml `type` | `hero_chassis_controller::HeroChassisController` |
| plugins.xml `base_class_type` | `controller_interface::ControllerBase` |
| `PLUGINLIB_EXPORT_CLASS` | 类 + `ControllerBase` |
| `library path` | `lib/libhero_chassis_controller` |

`package.xml`：

```xml
<export>
  <controller_interface plugin="${prefix}/hero_chassis_controller_plugins.xml"/>
</export>
```

改 cpp 必须重新 `catkin build`，改 yaml 一般只要重启 launch。

---

## 5. 控制器生命周期与线程关系

```text
gzserver
  gazebo_ros_control（硬件接口 + controller_manager）
    pluginlib 加载 HeroChassisController
      init()            一次：getHandle、subscribe、PID、advertise、tf listener、dynreconf
      starting()        每次切到 running：reset PID、位姿回原点、清 path、斜坡状态清零
      update(t, dt)     每个仿真周期
      以及 ROS 回调队列：cmdVelCallback / modeCallback / dynReconfigCb
```

`wasd_teleop` 是**另一个进程**，只发话题，不进控制器类。

建议纪律（对话和第 1 部分题解一致）：

- 回调里只写指令缓存（`vx_` 等）和时间戳，**不要** `setCommand`
- 控制、积分、TF 全部放 `update`，才能用 `period` 做离散时间
- 回调和 `update` 可能不同线程；当前实现是简单 double 赋值，没有锁。对本作业频率足够，正式产品才考虑原子/锁。

`starting()` 把 `x_, y_, th_` 置 0、清空 path：每次控制器重新 running 都从原点开始画轨迹，避免上次积分残留。

---

## 6. `update()` 数据流（当前实现，按代码顺序）

这是 2026-09-16 的 `HeroChassisController::update` 流水线，后续 agent 画图可直接用。

```text
1. 读物理量
   R = lx_ + ly_
   r = wheel_radius_
   四轮实测角速度 getVelocity() → wfl_real ... wbr_real

2. 指令看门狗
   若从未收到 cmd_vel，或距 cmd_last_time_ > 0.3 s
   → vx_=vy_=wz_=0

3. 默认车体系
   vx_cmd_ = vx_; vy_cmd_ = vy_; wz_cmd_ = wz_

4. 若 use_global_vel_ == true
   把 (vx_, vy_) 当作 global_frame（默认 odom）下的平面速度
   Vector3Stamped + tf_buffer_.transform(..., "base_link")
   成功则覆盖 vx_cmd_/vy_cmd_
   失败则 WARN 并保持车体模式回退
   wz 不转（偏航角速度在两系相同，平面假设）

5. 限幅 clamp_abs(·, max_vel_*)

6. 斜坡 slew(filt, cmd, max_acc_*, dt)
   → vx_filt_, vy_filt_, wz_filt_ 才进 IK

7. IK
   w_fl_ = (vx_filt_ - vy_filt_ - R * wz_filt_) / r
   ... 四轮

8. 误差 e = w_des - w_real
   setCommand(pid.computeCommand(e, period))   // 力矩

9. 发布 fl/des fl/act ... 和节流日志

10. FK（用实测轮速，不用期望轮速）
    vx_body_, vy_body_, omega_body_

11. 积分到 odom
    x,y 用当前 yaw 把车体速度旋到世界系再 * dt
    th += omega_body_ * dt

12. 发 /odom、追加 /chassis_path（上限 path_max_poses_=5000）、广播 TF
```

键盘节点在控制器外：按键 → `/cmd_vel`；Tab → `/chassis_use_global_vel`。

---

## 7. 运动学公式（IK / FK / 积分）

几何：X 型麦轮，`R = Lx + Ly`。

### 7.1 逆运动学 IK（车体速度 → 轮角速度）

代码（斜坡之后）：

```text
w_fl = (vx - vy - R * wz) / r
w_fr = (vx + vy + R * wz) / r
w_bl = (vx + vy - R * wz) / r
w_br = (vx - vy + R * wz) / r
```

和「轮心速度 = 平移 + ω×r」的关系：麦轮辊子约束把 `(vix, viy)` 合成到轮缘方向，最终常整理成上面四式。符号必须和 URDF 关节轴、辊子方向一致；接错轮等于整车横移/自旋全反。第 1 部分题解强调：**先开环小力矩验证方向，再上 PID**，否则符号错误会被 PID 捂成抖动。

当前代码已经闭环，调符号时仍应用 `rqt_plot` 看 des/act 是否同号、同趋势。

### 7.2 正运动学 FK（四轮实测 → 车体速度）

代码：

```text
vx_body    = r/4 * ( wfl + wfr + wbl + wbr)
vy_body    = r/4 * (-wfl + wfr + wbl - wbr)
omega_body = r/(4R) * (-wfl + wfr - wbl + wbr)
```

这是 IK 的最小二乘/伪逆在四轮无打滑时的逆。里程计必须用 **实测** `getVelocity()`，不能用 IK 期望，否则闭环「自己骗自己」：车没动 odom 也会走。

### 7.3 车体速度旋到 odom 再积分

`th_` 是底盘在 odom 下的偏航。

```text
x  += (vx_body * cos(th) - vy_body * sin(th)) * dt
y  += (vx_body * sin(th) + vy_body * cos(th)) * dt
th += omega_body * dt
```

平面 yaw 四元数：`tf2::Quaternion::setRPY(0, 0, th_)`，再 `tf2::toMsg`。

`/odom`：

- `header.frame_id = "odom"`
- `child_frame_id = "base_link"`
- `pose`：积分位姿
- `twist`：车体系 `vx_body_, vy_body_, omega_body_`（注意：标准里 twist 相对 child_frame，这样是对的）

TF 与 pose 同一套 `x_, y_, th_`，否则 RViz 里模型位姿和里程计箭头会打架。

路径 `/chassis_path`：`nav_msgs/Path`，`frame_id=odom`，每周期 push 一个 `PoseStamped`；超过 5000 点从头部删。`starting()` 会 `poses.clear()`。

---

## 8. PID 四轮转速环

### 8.1 初始化

```cpp
pid_fl_.init(ros::NodeHandle(controller_nh, "pid_fl"))
```

在 `controller_nh` 下再开子命名空间 `pid_fl`，对应 yaml：

```yaml
controller:
  hero_chassis_controller:
    pid_fl: { p: 100, i: 1.0, d: 0.7, i_clamp: 2.0 }
    pid_fr: { p: 100, i: 1.0, d: 0.7, i_clamp: 2.0 }
    pid_bl: { p: 100, i: 1.0, d: 0.7, i_clamp: 2.0 }
    pid_br: { p: 100, i: 1.0, d: 0.7, i_clamp: 2.0 }
```

**冒号后必须有空格**（见 3.6）。四个 `init` 有一个失败就 `ROS_ERROR` 并 `return false`，控制器加载失败。

`starting()` 里 `pid_*.reset()`，避免积分器带着上一次 residual。

### 8.2 每个周期

```text
e = w_des - w_real
tau = pid.computeCommand(e, period)
joint.setCommand(tau)
```

接口是 Effort，单位是力矩。P 从早期 0.5 调到 100 量级，说明仿真里麦轮/摩擦需要较大力矩增益才能跟上转速；具体以实车/仿真手感为准，用 `rqt_reconfigure`（PID 那一组）和 `rqt_plot` 对着 des/act 调。

`i_clamp` 限制积分项，防积分饱和。

### 8.3 和限幅/斜坡的关系

PID 追的是 **斜坡之后的期望轮速**。键盘突然给满速时，先被 `max_vel_*` 裁、再被 `max_acc_*` 拉斜坡，轮速期望不会一步跳满，力矩冲击小一些。dynamic_reconfigure 改的是这层限幅斜坡，不是 PID 那四个（PID 仍走 control_toolbox 自己的 reconfigure）。

---

## 9. 话题、TF、参数清单

### 9.1 订阅

| 话题 | 类型 | 句柄 | 回调 |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | root_nh | `cmdVelCallback` |
| `/chassis_use_global_vel` | `std_msgs/Bool` | root_nh | `modeCallback` → `use_global_vel_` |

### 9.2 发布

| 话题 | 类型 | 含义 |
|---|---|---|
| `/odom` | `nav_msgs/Odometry` | FK 积分里程计 |
| `/chassis_path` | `nav_msgs/Path` | odom 下轨迹 |
| `/controller/hero_chassis_controller/fl/des` | `Float64` | FL 期望轮速 |
| `/controller/hero_chassis_controller/fl/act` | `Float64` | FL 实测轮速 |
| 以及 fr/bl/br 的 des、act 共 8 个 | | |

### 9.3 TF

- 广播：`odom → base_link`（自己积出来的）
- 监听：`tf_buffer_` + `TransformListener`，全局速度模式要把 `global_frame` 下的 `(vx,vy)` 转到 `base_link`
- `vin.header.stamp = ros::Time(0)`：用 buffer 里最新可用变换（注意外推/过期时可能抛异常，代码有 catch）

### 9.4 yaml / param

```yaml
use_global_vel: true     # false=指令当车体系；true=当全局系
global_frame: odom
max_vel_x: 0.6
max_vel_y: 0.6
max_vel_w: 1.2
max_acc_x: 1.5
max_acc_y: 1.5
max_acc_w: 3.0
```

`init` 里 `controller_nh.param(...)` 读这些。运行中 `dynReconfigCb` 覆盖 max_vel/max_acc；`modeCallback` 覆盖 `use_global_vel_`。

`HeroChassis.cfg` 生成 `HeroChassisConfig`，字段与上面六个限幅斜坡一致。CMake：

```cmake
generate_dynamic_reconfigure_options(cfg/HeroChassis.cfg)
add_dependencies(${PROJECT_NAME} ${PROJECT_NAME}_gencfg)
```

头文件包含：

```cpp
#include <hero_chassis_controller/HeroChassisConfig.h>
```

这是生成头，不在源码树里，build 后出现在 devel。

---

## 10. 全局速度模式

题目后期要求：`/cmd_vel` 的 `linear.x/y` 可以解释为 **世界系（odom）速度**，而不是车头方向。

实现：

```cpp
if (use_global_vel_) {
  geometry_msgs::Vector3Stamped vin, vout;
  vin.header.stamp = ros::Time(0);
  vin.header.frame_id = global_frame_;  // 默认 "odom"
  vin.vector.x = vx_;
  vin.vector.y = vy_;
  vin.vector.z = 0;
  vout = tf_buffer_.transform(vin, "base_link");
  vx_cmd_ = vout.vector.x;
  vy_cmd_ = vout.vector.y;
}
```

物理意义：人按 W 表示「沿 odom 的 +x 走」，不管车头朝哪。TF 把这个向量旋进当前车体，IK 仍在 `base_link` 下做。

依赖：本控制器自己广播 `odom→base_link`。若 TF 还没出来，transform 失败，代码回退成车体模式并节流 WARN。因此 **必须先有自己的 TF**，全局模式才能稳。

`wz` 不变换：平面里世界竖直轴和车体竖直轴平行，偏航角速度相同。

切换来源：

1. yaml 初值 `use_global_vel`
2. 话题 `/chassis_use_global_vel`
3. `wasd_teleop` 的 Tab：翻转 bool 并 latch 发布（advertise 第三个参数 `true` 为 latch）

键盘在 Tab 切换时会把当前仍按住的键标 ignore，避免模式翻转瞬间继续用旧意图冲出去；并清 winner 状态。

---

## 11. 限幅、斜坡、指令超时

### 11.1 超时

```cpp
if (cmd_last_time_.isZero() ||
    (ros::Time::now() - cmd_last_time_).toSec() > 0.3) {
  vx_ = vy_ = wz_ = 0;
}
```

键盘节点 50 Hz 发 `/cmd_vel`；松手时 teleop 仍在发 0（winner=0）。若 teleop 挂了，0.3 s 后控制器自己刹。`starting()` 把 `cmd_last_time_` 置 `ros::Time(0)`，`isZero()` 为真，启动瞬间不会用垃圾指令。

### 11.2 clamp_abs

lambda，限幅到 `[-lim, lim]`；`lim<=0` 则输出 0。

### 11.3 slew

```text
max_dv = acc * dt
若 |target-current| <= max_dv → 直接到 target
否则 current 向 target 走 max_dv
acc<=0 → 不斜坡，直接 target
dt<=0  → 保持 current
```

状态 `vx_filt_` 等在 `starting()` 清零，避免一启动就带着上次速度。

---

## 12. wasd_teleop 键盘节点

独立可执行文件，CMake `add_executable(wasd_teleop ...)`，链 `X11`。

按键（小写 keysym）：

| 键 | 含义 |
|---|---|
| W/S | ±vx |
| A/D | ±vy（A 为 +y，ROS 左正） |
| Q/E | ±wz |
| Tab | 切换全局/底盘模式 |

`updateWinner`：同一轴正反键「先按下的是赢家」，松开后若另一键还按着则切换。避免 WS 同时按变成 0 或乱跳。

速度大小每圈从参数服务器读：

```text
/controller/hero_chassis_controller/max_vel_x
max_vel_y
max_vel_w
```

因此 rqt 改上限后，键盘满键速度也会变（下一周期 `nh.param`）。

X11 宏 `Bool/True/False/Status/None` 会和 ROS/std 冲突，所以 `#include <X11/keysym.h>` 之后立刻 `#undef`。

没有显示器时 `XOpenDisplay` 失败直接退出，SSH 无 X 转发不能用这个节点。

---

## 13. 构建与依赖

`package.xml` 与 `CMakeLists.txt` 需要一起改。当前 catkin COMPONENTS：

```text
roscpp roslint controller_interface hardware_interface geometry_msgs
pluginlib control_toolbox std_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs
dynamic_reconfigure
```

另：`find_package(X11 REQUIRED)`，仅 teleop 链接。

C++14，`-Wall -Werror`。改 cfg 后必须重新 build 以生成 `HeroChassisConfig.h`。

常用命令：

```bash
cd /home/lichen/DX_test/catkin_test
catkin build hero_chassis_controller
source devel/setup.bash
roslaunch hero_chassis_controller run_simulation_and_controller.launch
```

Gazebo 若 paused=true，要在 GUI 点 Play 仿真才步进，`update` 才会转。

---

## 14. 排错速查（对话真实踩过 + 推断）

| 现象 | 常见原因 |
|---|---|
| IDE 绿线 unused include | 头文件提前 include，声明里还没用到该类型 |
| launch XML-RPC None | yaml `{p:0.5}` 少空格 |
| `rqt_reconfigure` 未找到命令 | 不在 PATH，用 `rosrun rqt_reconfigure rqt_reconfigure`；先 source |
| rqt 窗口空 | 控制器没 load / 没 running |
| 订了 cmd_vel 车不动 | Gazebo 暂停；或订到了私有话题；或 IK 全 0；或 PID 太小；或关节名错 |
| getHandle 失败 | 关节字符串与 URDF 不一致 |
| 插件找不到 | yaml type、xml、EXPORT_CLASS、没 source devel、没 catkin build |
| 全局模式 WARN TF failed | odom→base_link 还没广播，或 frame 名写错 |
| odom 自己走车不动 | FK 误用了期望轮速而不是 getVelocity |
| 左右/前后反 | IK 符号或 FL/FR 关节对调 |
| 松手继续跑 | teleop 挂了且看门狗没写；或超时阈值太大 |

调试指令备忘：

```bash
rostopic echo /cmd_vel
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.2, y: 0, z: 0}, angular: {x: 0, y: 0, z: 0}}"
rostopic echo /odom
rosrun rqt_plot rqt_plot
rosrun rqt_reconfigure rqt_reconfigure
rosrun tf view_frames   # 或 tf2 等价工具看树
```

---

## 15. 当前头文件成员分类（方便对照）

公有：四个 `JointHandle`；`init` `update` `starting`。

私有回调：`cmdVelCallback` `modeCallback` `dynReconfigCb`；静态 `slew`。

指令缓存：`vx_ vy_ wz_`（来自话题，可能是全局系解释下的原始指令）。

进 IK 前：`vx_cmd_ vy_cmd_ wz_cmd_`（TF 之后、限幅之后）以及 `vx_filt_` 等（斜坡后）。

底盘几何：`wheel_radius_ lx_ ly_`。

期望轮速：`w_fl_ w_fr_ w_bl_ w_br_`。

PID 对象四个。

里程计：`vx_body_ vy_body_ omega_body_`，积分 `x_ y_ th_`。

TF：`tf_broadcaster_`，`tf_buffer_`，`tf_listener_` unique_ptr。

模式：`use_global_vel_` `global_frame_`。

其它：`cmd_last_time_`，`dyn_server_`，path 相关，des/act 八个 Publisher，`odom_pub_`，`cmd_vel_sub_`，`mode_sub_`。

---

## 16. 和分阶段题解的对应关系

| 阶段 | 题解文件 | 对话/代码现状 |
|---|---|---|
| 建包、getHandle、订 cmd_vel、IK、开环力矩 | 第一部分 | 对话前半：include、Subscriber、subscribe、ConstPtr、叉乘、gzserver 回调；代码已越过开环，直接 PID |
| 四轮 PID + rqt | 第二部分 | yaml None、rqt 命令找不到、des/act 话题 |
| FK、odom、TF、path | 第三部分 | 当前 cpp 后半已实现 |
| 全局速度 + TF 变换 | 第四部分 | `use_global_vel_`、Vector3Stamped、Tab 切换 |
| 限幅斜坡、看门狗、dynamic_reconfigure、wasd | 题解里可能分散 | 当前已实现，对话后半代码附件可见 |

开环验证阶段的历史代码（`setCommand(1.0)` 或 `setCommand(w_fl_)` 直接当力矩）**已被 PID 取代**，不要在复盘里把它写成现状。

---

## 17. 对话未改代码的原则

用户多次明确：**解析但不要改代码**。本文只记录，不包含对仓库的修改。后续 agent 若要改：

- yaml 空格问题当时已由用户自己修好（当前 pid 为 p:100）
- rqt 是环境/调用方式，不是改控制器
- 注释笔误、多余括号等属于可选清理

---

## 18. 可摘抄的关键代码锚点（行号随文件演化会漂，以符号为准）

- `init`：getHandle ×4；subscribe `/cmd_vel`；PID init ×4；advertise des/act ×8；`/odom` `/chassis_path`；param；tf listener；mode subscribe；dyn_server
- `starting`：PID reset；位姿 0；path clear；filt 0；cmd_last_time 0
- `cmdVelCallback`：三速度 + 时间戳
- `update`：看门狗 → 全局TF → clamp → slew → IK → PID → 发布轮速 → FK → 积分 → odom/path/tf
- `modeCallback` / `dynReconfigCb` / `slew`
- 文件末尾 `PLUGINLIB_EXPORT_CLASS`

关节名与 URDF 必须一致（已在 init 写死四字符串）。若换车改 URDF，这里是第一处会崩的地方。

---

## 19. 后续 agent 建议的整理目录（尚未执行）

可把本文拆成：

1. `语法FAQ.md`：宏、subscribe、ConstPtr、unused include、NodeHandle
2. `插件与gzserver回调.md`：pluginlib、进程、函数指针
3. `刚体速度与麦轮IKFK.md`：叉乘、四式、积分
4. `PID与yaml坑.md`：冒号空格、rqt 路径、des/act
5. `odom-TF-全局速度.md`
6. `wasd与斜坡看门狗.md`

拆的时候保留纯文本公式，引用本草稿章节号，避免再引入未渲染 LaTeX。

---

## 20. 一句话总览（给自己复习用）

人通过 `/cmd_vel` 给三个数；ROS 用你在 `init` 里登记的函数指针，在 gzserver 里调用类内回调把数存下来；`update` 里可选地用 TF 把世界速度旋到车体，限幅斜坡后做麦轮 IK，PID 出力矩给 Gazebo 关节；同时用实测轮速 FK、积分、发 odom/TF/轨迹。gzserver 从不解析你的函数名字符串；yaml 冒号必须有空格；`rqt_reconfigure` 要用 `rosrun` 启动。

---

*草稿结束。源码以工作空间内文件为准；本文描述若与源码冲突，信源码。*
)
