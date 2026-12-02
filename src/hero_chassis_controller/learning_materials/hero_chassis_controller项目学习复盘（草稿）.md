# hero_chassis_controller 项目学习复盘（草稿）

> **本文档性质**：草稿。把 2026-09-10～2026-09-16 围绕 `hero_chassis_controller` 的问答、题目对照、实现链路、CMake / X11 / dynamic_reconfigure / WASD 遥控、以及当前源码状态尽量原样堆进来，供后续 agent 整理成正式题解 / 答辩稿 / 分章节 md。  
> **工程路径**：`/home/lichen/DX_test/catkin_test/src/hero_chassis_controller`  
> **仓库 origin**：`git@github.com:ytyhtlc/hero_chassis_controller_shuang.git`  
> **作者 / package.xml**：shuang，`2129274677@qq.com`，license BSD  
> **同目录已有分章**：`第一部分-建包订阅IK开环力矩.md`、`第二部分-四轮转速PID调参.md`、`第三部分-FK里程计odom与TF.md`、`第四部分-全局速度模式TF.md`。本文是对话全量复盘，会和那四份重叠，重叠处以「对话里强调过的易混点」为主。  
> **给后续 agent**：不要删易混点；可拆成第 5 部分（WASD / 斜坡 / dynreconf）和第 0 部分（CMake / X11 / argc）。当前代码已含 `/chassis_path` 轨迹，对话前期没有专门讲 path，本文末尾按现码补上。

---

## 0. 这份复盘覆盖什么

对话里明确讨论过、需要写进学习笔记的块：

1. 选做 6（自己发 odom/TF）和选做 7（用 TF 把世界系 cmd 旋到车体）**不是同一功能**。
2. README / LICENSE / 代码规范（只给文案，当时约定不改仓库）。
3. rqt 实时改 PID：不是改参数服务器再映射内存；是 `control_toolbox::Pid::init(NodeHandle)` 自带 `dynamic_reconfigure`。
4. 自己的 `cfg/HeroChassis.cfg`：编译期菜单，生成 `HeroChassisConfig.h`，给限速/斜坡，不是 PID。
5. CMake：`find_package` 第一个参数才是变量前缀；`generate_dynamic_reconfigure_options` 的结构；**`${X11_INCLUDE_DIR}` 不是生成头路径**。
6. `add_executable` / `add_dependencies` / `target_link_libraries` 第一参数必须是 target 名 `wasd_teleop`。
7. `modeCallback` / `dynReconfigCb` / `slew`；成员 `mode_sub_` / `cmd_last_time_` / `dyn_server_`。
8. `HeroChassisConfig` 报红：头文件 build 后才出现在 `devel/include/...`。
9. `wasd_teleop.cpp` 全流程：X11 轮询、赢家、ign、Tab、Twist 发布、`spinOnce`/`sleep`。
10. `keyDown`、KeySym / KeyCode、位图；`argc/argv`、`char **`、`ros::init`、进程启动链、X 服务器。

题目出处：`simple_chassis_controller/doc/requirement.md`（总分 130）。

---

## 1. 题目地图：必做 / 选做 vs 当前实现

### 1.1 必做

| 项 | 分 | 含义 | 和本包关系 |
|---|---|---|---|
| 跑 `rm_description` assignment 分支 | 5 | Gazebo 英雄底盘模型 | launch 里 `include hero.launch` |
| 学并跑 `simple_chassis_controller` | 10 | CLion 编译/Debug，attach **gzserver**（题目拼写 gzsever），catkin-tool，pluginlib | 本包是在它之后新写的控制器插件 |

### 1.2 选做（本包真正要交的）

| 项 | 分 | 当前实现要点 |
|---|---|---|
| 1 新包 `hero_chassis_controller` | 10 | 以 rm_template 为模版；CMakeLists / package.xml / README 要跟上后面需求 |
| 2 版本管理 | 10 | 合理 commit；origin 已指向 GitHub |
| 3 代码规范 | 10 | ROS C++ Style **或** Google C++ Style，全包统一 |
| 4 四轮 PID | 20 | 四个 `control_toolbox::Pid`；yaml 可调；rqt_plot + rqt_reconfigure |
| 5 IK | 20 | `/cmd_vel` 当 **base_link** 速度；轴距轮距可配置（现码 `lx_/ly_/wheel_radius_` 仍是成员默认值，yaml 尚未全部参数化） |
| 6 FK 里程计 | 15 | 轮速 → 车体速度 → 积分 `/odom`；TF `odom → base_link` |
| 7 世界系速度 | 15 | 同一 `/cmd_vel` 视为 odom/map；TF 转到 base_link；yaml 切两种模式 |
| 8 特色 | 15 | WASD 节点、限速限加速度、rqt 动态改、Tab 切模式、`/chassis_path` 轨迹 |

### 1.3 对话里反复强调的功能切分（选做 6 ≠ 选做 7）

**选做 6（已有 odom/TF 广播）**：轮子转了多少 → 估计自己在哪。输入是轮子实际转速，输出是位姿和 **广播** TF。

**选做 7（用 TF 改控制语义）**：人想沿世界系某方向走 → 车体该怎么动。输入是世界系 `cmd_vel`，输出是旋到车体的速度再进 **同一套 IK**。**查询** 选做 6 造出来的 TF。

同一组旋转，正反用：

| | 选做 6 | 选做 7 |
|---|---|---|
| 输入 | 四轮实际角速度 | 世界系 cmd |
| 方向 | 车体系速度 → 世界系，再积分 | 世界系速度 → 车体系，再 IK |
| TF | **广播** `odom → base_link` | **查询** 同一条（`transform` / 题目写 `transformVector`） |
| 目的 | 估计自己在哪 | 车头转了仍沿地图固定方向走 |

只开 `global_frame: odom` 时，用自己积的 `th_` 做逆旋转数值上能对，但题目要求走 TF：答辩会问 `transformVector`；`global_frame` 若是 `map` 必须查外部定位；变换必须在 **每个 `update()`** 做，不能只在 `cmdVelCallback` 做一次。

自己广播再查自己：正常，不是循环依赖。查不到：保持上一帧或退回底盘模式，避免抽搐。

**过关现象**：发 `linear.x=1` 再原地转。底盘模式永远朝车头走；全局模式一直沿 odom +x，四轮期望组合会变。

骨架：`use_global_vel_`、`global_frame_`、`tf_listener_` 在对话初期已经读参、建 listener，但 `update()` 一度没用它们。后来补上 `if (use_global_vel_) { tf_buffer_.transform(vin, "base_link"); }`。ω 平面一般不转。

---

## 2. 整车数据流（当前代码，含斜坡和 path）

```text
键盘 wasd_teleop (独立进程, 50Hz)
  XQueryKeymap → winner ±1/0 × max_vel_*
  → /cmd_vel (Twist)
  Tab 边沿 → /chassis_use_global_vel (Bool, latch)

gzserver 进程里的插件 HeroChassisController::update
  cmdVelCallback: vx_, vy_, wz_, cmd_last_time_
  modeCallback:   use_global_vel_
  dynReconfigCb:  max_vel_*, max_acc_*

  超时 0.3s → vx_=vy_=wz_=0
  vx_cmd_ 初值 = vx_
  若 use_global_vel_: TF 把 (vx,vy) 从 global_frame 旋到 base_link → vx_cmd_, vy_cmd_
  clamp |v| ≤ max_vel_*
  slew → vx_filt_（匀加速）
  IK(vx_filt_) → 四轮期望角速度
  e = des - act
  Pid.computeCommand → EffortJointInterface.setCommand
  发布 fl/des, fl/act, ...
  FK(实际轮速) → vx_body_
  积分 → x_, y_, th_
  发布 /odom ，广播 TF odom→base_link
  追加 PoseStamped → /chassis_path
```

速度变量三层（对话笔记原句）：

```text
vx_        ← cmdVelCallback：话题目标（可能是世界系，取决于模式）
vx_cmd_    ← update 里 TF 后：车体系目标
vx_filt_   ← slew：按 max_acc_* 匀加速后，才进 IK
```

几何常量（与前几部分题解一致）：`wheel_radius_ = 0.07625`，`lx_ = ly_ = 0.2`，`R = lx_ + ly_ = 0.4`。

IK（进 IK 的是 filt 后的车体系速度）：

```text
w_fl = (vx - vy - R*wz) / r
w_fr = (vx + vy + R*wz) / r
w_bl = (vx + vy - R*wz) / r
w_br = (vx - vy + R*wz) / r
```

FK（用 **实际** 轮速，不用期望）：

```text
vx_body = r/4 * (wfl + wfr + wbl + wbr)
vy_body = r/4 * (-wfl + wfr + wbl - wbr)
omega   = r/(4R) * (-wfl + wfr - wbl + wbr)
```

积分：

```text
x += (vx*cos(th) - vy*sin(th)) * dt
y += (vx*sin(th) + vy*cos(th)) * dt
th += omega * dt
```

关节名（EffortJointInterface）：`left_front_wheel_joint`、`right_front_wheel_joint`、`left_back_wheel_joint`、`right_back_wheel_joint`。

插件导出：

```cpp
PLUGINLIB_EXPORT_CLASS(hero_chassis_controller::HeroChassisController,
                       controller_interface::ControllerBase)
```

`hero_chassis_controller_plugins.xml` 里 `class name="hero_chassis_controller/HeroChassisController"`，`package.xml` export 该 xml。launch 用 `controller_manager/spawner` 拉起 `controller/hero_chassis_controller` 和 `joint_state_controller`，并额外起 `wasd_teleop` 节点。

---

## 3. 控制器生命周期与成员职责

### 3.1 `init(effort_joint_interface, root_nh, controller_nh)`

- 拿四个 `JointHandle`。
- `root_nh.subscribe("/cmd_vel", ...)`：速度指令走全局话题。
- 四个 PID：`pid_xx_.init(ros::NodeHandle(controller_nh, "pid_xx"))`。失败 `ROS_ERROR` 并 `return false`。
- 相对 `controller_nh` advertise `fl/des`、`fl/act` 等，给 rqt_plot。
- `root_nh.advertise("/odom")`、`/chassis_path`。
- `controller_nh.param`：`use_global_vel`、`global_frame`、`max_vel_*`、`max_acc_*`。
- `tf_listener_.reset(new tf2_ros::TransformListener(tf_buffer_))`。
- `mode_sub_` 订 `/chassis_use_global_vel`。
- `dyn_server_.reset(new Server<HeroChassisConfig>(controller_nh))` + `setCallback(boost::bind(&...dynReconfigCb, this, _1, _2))`。

`unique_ptr` 的原因（对话原意）：`TransformListener`、`dynamic_reconfigure::Server` 需要 NodeHandle / 不能在控制器默认构造时建好，只能 `init()` 里 `reset`。

### 3.2 `starting(time)`

PID `reset()`；`x_,y_,th_=0`；`path_msg_.poses.clear()`；`vx_filt_` 等清零；`cmd_last_time_ = ros::Time(0)`（之后 `isZero()` 会被当成「还没收到过 cmd」，速度保持 0）。

### 3.3 三个回调 + `slew`

**`cmdVelCallback(const geometry_msgs::Twist::ConstPtr &msg)`**  
话题回调。`msg->linear.x/y`、`angular.z` 写入 `vx_/vy_/wz_`，`cmd_last_time_ = ros::Time::now()`。不管当前是底盘模式还是全局模式，这里只存「话题上的数」；解释权在 `update()`。

**`modeCallback(const std_msgs::Bool::ConstPtr &msg)`**  
`use_global_vel_ = msg->data`。运行时切模式，不必改 yaml、不必重载控制器。Tab 从键盘节点发 Bool。

**`dynReconfigCb(HeroChassisConfig &config, uint32_t level)`**  
`dynamic_reconfigure::Server` 回调，不是话题。`config` 非 const 引用（可钳位后写回 rqt）；`level` 是 `gen.add` 的位掩码，`.cfg` 里全是 0，现码 `(void)level`。把 `config.max_vel_x` 等拷进成员。不写这个回调，滑条不动内存。

**`slew(current, target, acc, dt)` 静态函数，不是回调**  
`dt<=0` 返回 current；`acc<=0` 直接跳到 target；否则本拍最多变 `acc*dt`。用于 `vx_filt_`。

### 3.4 三个对象（头文件里 `use_global_vel_` 后面那组）

| 成员 | 类型 | 功能 |
|---|---|---|
| `mode_sub_` | `ros::Subscriber` | 订 Bool，进 `modeCallback` |
| `cmd_last_time_` | `ros::Time` | 上次 `/cmd_vel` 时刻；`update` 里超过 ~0.3s 清零目标。键盘松开后话题若仍在发 0 也可以停；节点挂了靠超时 |
| `dyn_server_` | `unique_ptr<Server<HeroChassisConfig>>` | 对外提供 rqt 的 set_parameters；滑条 → `dynReconfigCb` |

### 3.5 `update()` 关键顺序（现码）

1. 读四轮实际角速度、算 `R,r`。
2. 超时清 `vx_/vy_/wz_`。
3. `vx_cmd_ = vx_` … 然后可能 TF。
4. `dt = period.toSec()`。
5. `clamp_abs` 再 `slew`。
6. IK → 误差 → PID 力矩 → 发 des/act。
7. FK → 积分 → `/odom` → 追加 path（超 `path_max_poses_` 5000 就从头砍）→ TF。

TF 失败：catch `tf2::TransformException`，`vx_cmd_` 已等于 `vx_`，等于退回底盘模式。`vin.header.stamp = ros::Time(0)` 表示用最新 TF。

---

## 4. PID 与 rqt：哪一段代码在「实时改参」

**源码里没有单独写一套 rqt 逻辑。** 关键就这一句：

```cpp
pid_fl_.init(ros::NodeHandle(controller_nh, "pid_fl"))
```

`control_toolbox::Pid::init(NodeHandle)` 文档写明 *Initializes dynamic reconfigure for PID gains*：

1. **启动时**从参数服务器读 `p/i/d/i_clamp`，拷进 Pid 对象自己的 Gains（控制回路用这份内存，**不是每个周期 getParam**）。
2. 在该命名空间起 `dynamic_reconfigure::Server`（类型是库自带的 `control_toolbox::ParametersConfig`，不是你的 `HeroChassisConfig`）。

`rqt_reconfigure` 是这套协议的 GUI：**服务调用** `set_parameters` → Pid 内部 `dynamicReconfigCallback` → `setGains()`。  
**不是**「rqt 改参数服务器，再神秘映射进进程内存」。参数服务器上的值通常会被同步，但轮速环认的是对象里的增益。

若改成 `initPid(p,i,d,...)` 写死数字、不给 NodeHandle，rqt 调不了四轮 PID。

**rqt_plot ≠ rqt_reconfigure**：plot 订你发的 `fl/des`、`fl/act` 看曲线，不改增益。

yaml 现参（`config/controllers.yaml`）示例：`p: 100, i: 1.0, d: 0.7, i_clamp: 2.0`；`use_global_vel: true`；`global_frame: odom`；以及 `max_vel_*` / `max_acc_*`。

命名空间大约：`/controller/hero_chassis_controller/pid_fl`（launch 把 yaml 垫在 `controller:` 下，spawner 参数是 `controller/hero_chassis_controller`）。

---

## 5. 自己的 `.cfg`：限速菜单，不是 PID

文件：`cfg/HeroChassis.cfg`（Python，**编译时**被执行，不是车在跑时）。

```python
#!/usr/bin/env python
PACKAGE = "hero_chassis_controller"
from dynamic_reconfigure.parameter_generator_catkin import *
gen = ParameterGenerator()
gen.add("max_vel_x", double_t, 0, "W/S ceiling (m/s)", 0.6, 0.0, 50.0)
# name, type, level, 说明, 默认, min, max
exit(gen.generate(PACKAGE, "hero_chassis_controller", "HeroChassis"))
```

`generate` 三个参数：包名、节点类型名、**配置类型名**。第三个 `"HeroChassis"` 必须和

```cpp
#include <hero_chassis_controller/HeroChassisConfig.h>
dynamic_reconfigure::Server<hero_chassis_controller::HeroChassisConfig>
```

对上（生成器拼 `HeroChassis` + `Config`）。

作用一句话：**动态参数的菜单定义**。编译期变成 `*Config.h` + Python 模块 + rqt 说明书；运行期还要 `Server` + 回调，滑条才会改车。

和 PID 对比：

| | 四轮 PID | HeroChassis.cfg |
|---|---|---|
| `.cfg` 谁写 | control_toolbox 自带 | 自己建 |
| 代码入口 | `pid_xx_.init(nh)` | 自己 `Server` + `dynReconfigCb` |
| rqt 条目 | p/i/d | max_vel_* / max_acc_* |

CMake 必须：`find_package(catkin ... dynamic_reconfigure)` + **`generate_dynamic_reconfigure_options(cfg/HeroChassis.cfg)` 在 `catkin_package()` 之前**。宏来自 dynamic_reconfigure 包，不是 CMake 内置。每个 cfg 生成 `devel/include/<pkg>/<Name>Config.h`，并建 target `${PROJECT_NAME}_gencfg`。库要 `add_dependencies(... ${PROJECT_NAME}_gencfg)`，否则可能先编译 cpp、头还不存在。

CLion 报「找不到 HeroChassisConfig.h」：工作区 `include/` 里本来就没有这个文件。`catkin build` 成功后出现。Reload CMake，确认 include 含工作空间 `devel/include`。

**笔记里「拖滑条改 param，每拍 getParam」** 是捷径。正路是回调写成员。键盘节点对 `max_vel_*` 用了每拍 `nh.param`（读幅值）；加速度斜坡在控制器 `slew`，键盘只发阶跃目标。

---

## 6. CMake 易混点（对话里纠了很久）

### 6.1 `find_package` 前缀

前缀跟 **第一个参数（包名）**，不是 `COMPONENTS` 里的名字。

```text
find_package(X11 REQUIRED)
  → X11_FOUND, X11_INCLUDE_DIR, X11_LIBRARIES
  FindX11.cmake 官方是 X11_INCLUDE_DIR（单数），不是 X11_INCLUDE_DIRS

find_package(catkin REQUIRED COMPONENTS roscpp dynamic_reconfigure ...)
  → 前缀仍是 catkin_
  COMPONENTS 被合并进 catkin_INCLUDE_DIRS / catkin_LIBRARIES
  加 dynamic_reconfigure 是为了头文件、库、以及 generate 宏
```

### 6.2 `${X11_INCLUDE_DIR}` ≠ 生成的 .h 路径

X11 变量指向系统图形库头（如 `/usr/include` 里的 `X11/X.h`）。  
`HeroChassisConfig.h` 在 `devel/include/hero_chassis_controller/`。  
generate 宏自己 `include_directories(BEFORE devel/include)`，不经过 `X11_*`。

底盘控制器插件本身通常不需要 X11。X11 是 **wasd_teleop** 扫键盘用的。笔记把 `find_package(X11)` 写在 generate 旁边，容易让人以为「X11 变量 = 生成头路径」。

### 6.3 三条命令绑同一个 target

```cmake
add_executable(wasd_teleop src/wasd_teleop.cpp)
add_dependencies(wasd_teleop ${catkin_EXPORTED_TARGETS})
target_link_libraries(wasd_teleop ${catkin_LIBRARIES} ${X11_LIBRARIES})
```

第一参数都是 **目标名** `wasd_teleop`，不是键盘字母 WASD，也不是源文件名（可以同名）。  
`add_dependencies(A B)` = 编 A 之前先完成 B。  
`${catkin_EXPORTED_TARGETS}` = **别的包** 的生成物。本包 `_gencfg` 要用 `${PROJECT_NAME}_gencfg`。wasd_teleop.cpp **当前不 include HeroChassisConfig.h**，所以可以不依赖 `_gencfg`；库必须依赖。

空的 `add_dependencies()` 语法不完整。

现 CMakeLists 还 `roslint_cpp()`、`-Wall -Werror`、C++14。`catkin_package` 的 `LIBRARIES` 是空的（插件库仍 `add_library` 编出来了，是否 export 给别的包另说）。

---

## 7. README / LICENSE / 代码规范（当时只给文案）

选做 1 要求 README 随需求更新。选做 3：ROS C++ Style **或** Google，二选一。

### 7.1 规范常见条目（ROS1 wiki + 模板习惯）

| 对象 | 常见 |
|---|---|
| 包名、文件、话题 | snake_case |
| 头文件 | ROS `.h`（本包如此） |
| 类 | CamelCase |
| 函数 | ROS1 常用 camelCase（`cmdVelCallback`） |
| 成员 | 末尾 `_` |
| 缩进 | **2 空格**（本包很多 4 空格，规范分看统一不看死抠） |
| 行宽 | ~120 |
| 头文件 | include guard 或 pragma once；不要 `using namespace` |

`rm_template` 更接近 2 空格 + 成员 `_` + 类 CamelCase。评的人主要看有没有混用。本包成员 `_`、类名、文件名已经对上大半。

LICENSE 文件名是 **`LICENSE`**（不是 LISENCE），BSD 3-Clause，和 `package.xml` 的 `<license>BSD</license>`、模板一致。版权写自己（shuang, 2026），不要抄 Peter Fankhauser。

README 结构可仿 `simple_chassis_controller`：Overview、License、Install（catkin build）、Usage、Config、Launch、Topics、Parameters。键盘遥控：`rosrun hero_chassis_controller wasd_teleop`（现 launch 已自动起）。

---

## 8. wasd_teleop.cpp 全解析

独立可执行文件，**不是**控制器插件。CMake `add_executable`。职责：把键盘变成 `/cmd_vel` 和模式 Bool。不控轮、不算 IK。

### 8.1 匿名命名空间两个函数

**`keyDown(const char keys[32], KeyCode code)`**  
从 `XQueryKeymap` 的 256bit 位图取一键是否按下。`code==0` 当无效。最后一行：

```cpp
return (keys[code / 8] & (1 << (code % 8))) != 0;
```

返回 **bool**（true 按下），不是键码。`code/8` 字节下标，`code%8` 位下标。

库：**libX11**（`<X11/Xlib.h>` `<X11/keysym.h>`），不是 ROS 包。

三层编码：

```text
KeySym  XK_w = 0x0077   逻辑符号，头文件写死
KeyCode unsigned char   这台 X 服务器给物理键的 8~255 编号，随布局/机器变
keymap  char[32]        当前哪些 KeyCode 按着
```

`XKeysymToKeycode(dpy, XK_w)` 在当前服务器、当前布局下问「逻辑 W」对应哪个 KeyCode。换 AZERTY 后 XK_w 仍是 0x0077，KeyCode 可能变。

现码在 include X11 后 `#undef Bool/True/False/Status/None`，避免和 `std_msgs/Bool` 宏冲突（X11 头会定义 Bool）。

**`updateWinner(bool pos, bool neg, int *winner)`**  
对键互斥。`*winner`：+1 / -1 / 0。先按下的占住；松开后若对面还按着就交给对面；同时按且当前为 0 则不选边。

现码逻辑（对话中途有一版用了位运算 `&` 且会把仍按着的赢家清 0，**是 bug**；现文件已改回「仅当本方向松开才切换」）：

```text
winner==+1 且 pos 仍 true → 不动
winner==+1 且 pos 松开 → neg? -1 : 0
-1 对称
0 且 pos!=neg → 谁 true 谁赢
```

三轴：W/S→win_x，A/D→win_y，Q/E→win_z。注意 A 是 +Y（pos），D 是 -Y（neg），和「A 左 D 右」在车体系/odom 下的符号以现码为准。

### 8.2 `main(argc, argv)` 从哪来、为什么给 `ros::init`

C/C++ 标准入口。操作系统 + C 运行时把命令行变成 `argc`/`argv`，**不是 rosrun 发明的**。

```text
rosrun 包名 节点名 [额外参数]
  → 脚本找到 devel/lib/hero_chassis_controller/wasd_teleop
  → exec 该二进制
  → 内核创建进程，crt 调 main(argc, argv)
  → ros::init(argc, argv, "wasd_teleop")
```

直接 `./wasd_teleop` 同样进 `main`。  
`char **argv`：`char *` 是一个 C 字符串；`char **` 是「字符串指针的数组」。等价于 `char *argv[]`。

`ros::init`：连 Master、默认节点名、解析 remap（`/cmd_vel:=/foo`）和 `__name:=`、`_param:=`。不 init 就不能 advertise。  
**只有 ROS 节点需要**；控制器插件没有自己的 `main`，活在已 init 的 gzserver 里。

示例：`rosrun hero_chassis_controller wasd_teleop` → 通常 `argc=1`，`argv[0]`=二进制路径。带 remap 则后面还有字符串。

`NodeHandle pnh("~")` 现码建了未用。

### 8.3 Display / X 服务器

X 服务器（Xorg / XWayland）是长期进程，占显示器键盘鼠标。客户端经套接字连接。

```text
键盘硬件 → X 服务器
              ↑ XOpenDisplay(nullptr) 用 $DISPLAY（常 :0）
              ↑ wasd_teleop
```

连不上（无桌面、SSH 无 X 转发）`return 1`。  
`XCloseDisplay` 在 `while` 结束后。

### 8.4 启动其余部分

- advertise `/cmd_vel`；`/chassis_use_global_vel` **latch=true**，晚启动的控制器仍能拿到最后一次模式。
- `nh.param("/controller/hero_chassis_controller/use_global_vel", ...)` 与 yaml、控制器 init 同一项，发初始 Bool。
- `win_*`、`ign_*`、`tab_prev` 初值。
- `ros::Rate(50.0)`。

### 8.5 循环

1. `XQueryKeymap` → `raw_*`。
2. 某键松开 → 对应 `ign_*=false`。
3. Tab **上升沿**（`raw_tab && !tab_prev`）：翻转 `use_global`，latch 发布，赢家清零，**当时还按着的键 ign=true**（必须松手再按，避免切坐标系后 W 仍按着猛冲）。
4. `tab_prev = raw_tab`。
5. `updateWinner(raw_w && !ign_w, ...)`。
6. 每拍 `nh.param` 读 `max_vel_*`（跟 rqt；斜坡不在这里）。
7. `Twist`：`linear.x = win_x * max_vx` 等，publish。
8. `spinOnce()` + `rate.sleep()`。

`spinOnce`：处理 ROS 回调/关闭。本节点几乎无订阅，仍要让 `ros::ok()` 能响应 Ctrl+C。  
`rate.sleep()`：补齐约 20ms 周期。

`static_cast<double>(win_x) * max_vx`：赢家 ±1/0 × 上限。未填的 Twist 字段保持 0。

### 8.6 和控制器的话题对表

```text
W/S A/D Q/E  → Twist ±max_vel → /cmd_vel → cmdVelCallback
Tab          → Bool           → /chassis_use_global_vel → modeCallback
rqt 滑条     → Server → dynReconfigCb（控制器限幅/斜坡）
             → param  → 键盘节点每拍 param（只改发出去的幅值）
```

同一条 `linear.x`：底盘模式 = 车头向前；全局模式 = odom+x，再 TF。所以切 Tab 必须 ign + 清赢家。

---

## 9. 路径 `/chassis_path`（现码有，对话前期没专题讲）

`init`：`path_pub_ = root_nh.advertise<nav_msgs::Path>("/chassis_path", 1)`，`path_msg_.header.frame_id = "odom"`。  
`starting`：`poses.clear()`。  
`update` 在发完 odom 后：把当前 `odom.pose.pose` 做成 `PoseStamped` `push_back`；超过 `path_max_poses_`（5000）从 `begin` 擦掉多余；publish。RViz 用 Path 显示走过的轨迹。属于选做 8 / 答辩展示，不替代 `/odom`。

---

## 10. 文件清单（当前包）

```text
hero_chassis_controller/
  CMakeLists.txt
  package.xml
  README.md
  LICENSE                    # 若已按 BSD 添加
  hero_chassis_controller_plugins.xml
  cfg/HeroChassis.cfg
  config/controllers.yaml
  launch/run_simulation_and_controller.launch
  include/hero_chassis_controller/hero_chassis_controller.h
  src/hero_chassis_controller.cpp   # 插件
  src/wasd_teleop.cpp               # 节点
```

launch 现已同时 spawn 控制器、joint_state、`wasd_teleop`。仿真 `paused:=true`，`roller_type:=realistic`。

依赖（package.xml）：roscpp、roslint、geometry_msgs、controller_interface、hardware_interface、forward_command_controller、pluginlib、rm_description、control_toolbox、std_msgs、nav_msgs、tf2、tf2_ros、tf2_geometry_msgs、dynamic_reconfigure。X11 在 CMake `find_package(X11)`，通常不写进 package.xml 的 catkin depend。

---

## 11. 调试与运行提示（题目 + 对话）

- 编：`catkin build`（不要 catkin_make）。
- 跑：`roslaunch hero_chassis_controller run_simulation_and_controller.launch`。
- 调 PID：`rqt_reconfigure` 找 `pid_fl` 等；`rqt_plot` 画 `~/fl/des` vs `~/fl/act`（注意命名空间，可能在 `/controller/hero_chassis_controller/...`）。
- 调限速：同一 rqt 里 HeroChassis 那组滑条；键盘幅值和控制器 clamp/slew 都会受影响（param + 回调两条路）。
- Debug 控制器：CLion attach **gzserver**（题目原文 gzsever）。键盘节点是另一进程 `wasd_teleop`。
- 无 X 则 wasd_teleop 直接报 cannot open X11 display。

---

## 12. 对话中的错误理解（给后续稿件当「易错」）

1. 「我已经发了 odom TF，选做 7 不就是同一功能吗？」——6 造 TF，7 用 TF 改 cmd 语义。  
2. 「rqt 改的是参数服务器，控制器每拍去读。」——PID 是 dynreconf 服务改 Pid 内存；自己的限幅正路也是回调。键盘节点对 max_vel 才每拍 param。  
3. 「`.cfg` 运行时执行。」——编译期生成头。  
4. 「`${X11_INCLUDE_DIR}` 是生成 .h 的路径。」——系统 X11 头。  
5. 「`find_package(catkin COMPONENTS dynamic_reconfigure)` 的前缀是 dynamic_reconfigure_。」——前缀是 catkin_。  
6. 「`add_dependencies` 第一参数写 wasd。」——写 target 全名 `wasd_teleop`。  
7. 「HeroChassisConfig 是我漏写的类。」——build 生成。  
8. 「KeyCode 全球统一。」——KeySym 相对固定；KeyCode 随服务器/布局。  
9. 「rosrun 会调用我的 main 并注入 ROS 专用 argc。」——通用 exec；rosrun 只找二进制。  
10. `updateWinner` 一度写成 `(!pos & neg)` 且赢家仍按时也会被置 0，与注释「先按下获胜」矛盾；现码已修。

---

## 13. 建议后续 agent 怎么拆正式稿

可按已有「部分 1～4」风格新增：

- **部分 5**：选做 8——WASD、超时、clamp、slew、HeroChassis.cfg、dyn_server、Tab 切模式、path。  
- **附录 A**：CMake find_package / gencfg / X11 变量。  
- **附录 B**：X11 KeySym/KeyCode/keymap、argc/argv、ros::init。  
- 把 README 里「键盘用 teleop_twist_keyboard」改成实际 `wasd_teleop`（现 README 仍偏旧）。  
- 轴距轮距是否要从 yaml 读：题目选做 5 要求可配置，现码硬编码默认值，正式稿可标「待补」。  
- 全局模式 TF：现码用 `tf_buffer_.transform(Vector3Stamped, "base_link")`，题目参考写 `transformVector`，答辩时能说出「转的是向量不是点、ω 不转」即可。

---

## 14. 关键源码锚点（便于对照，非正式摘录义务）

控制器 `init` PID + dynreconf + mode_sub：`hero_chassis_controller.cpp` 的 `init()`。  
`update` 超时 → TF → clamp → slew → IK → PID → FK → odom → path → TF。  
`wasd_teleop.cpp`：`keyDown`、`updateWinner`、`main` 循环末尾组 Twist。  
`cfg/HeroChassis.cfg`；`CMakeLists.txt` 中 `generate_dynamic_reconfigure_options` 与 `add_executable(wasd_teleop)`。

（草稿完。后续可删重复、补截图、按答辩口述改成更短的「一页纸」版本。）
