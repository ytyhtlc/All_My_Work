# 麦轮 IK / FK 详解：原理、推导与应用

本文只讲**速度运动学**（velocity kinematics），也就是：**某一时刻底盘有多快、轮子该转多快**。位置（走了多少米）由速度**积分**得到，属于 FK 的延伸（里程计）。

---

## 一、先建立直觉：麦轮为什么能横移？

普通车轮：只能沿轮子**滚动方向**产生速度。

麦轮：轮缘上有一圈 **45° 斜置的辊子**。地面接触时，轮子可以“滑过”与辊子平行的方向，**有效驱动力沿辊子方向**（垂直于轮轴、沿辊子）。

四个麦轮辊子呈 **X 型** 布置时：

- 四轮同向同速 → **前进 / 后退**
- 左前、右后 vs 右前、左后 **反向** → **左 / 右平移**
- 对角同向、相邻反向 → **原地旋转**

所以：**一个底盘速度 (vx, vy, ω)，可以分解成四个不同的轮速**。这就是 IK。  
反过来，**读四个轮子的实际转速，可以反推底盘在动什么**，这就是 FK。

---

## 二、问题定义：IK 和 FK 各算什么？

|              | **逆运动学 IK**                  | **正运动学 FK**                           |
| ------------ | -------------------------------- | ----------------------------------------- |
| **输入**     | 期望底盘速度 (vx, vy, ω)         | 四个轮子实际角速度 (ω₁~ω₄)                |
| **输出**     | 四个轮子期望角速度               | 底盘实际速度 (vx, vy, ω)                  |
| **在题目里** | 订阅 `/cmd_vel` → 算四轮目标转速 | `getVelocity()` → 算底盘速度 → 发 `/odom` |
| **在控制里** | 给 PID 的“期望值”                | 观测值 / 里程计来源                       |

```
                    IK                          FK
/cmd_vel ──→ (vx,vy,ω) ──→ (ω_fl…ω_br) ──→ 物理仿真 ──→ 实际轮速 ──→ (vx,vy,ω) ──→ /odom
                ↑                                              ↑
           你下发的指令                                    传感器读回
```

---

## 三、坐标系与符号约定（必须先统一）

题目要求参照仿真里的 **base_link**，ROS 常用约定：

| 符号               | 含义                                  |
| ------------------ | ------------------------------------- |
| **x**              | 车头方向，**前为正**                  |
| **y**              | 车左方向，**左为正**                  |
| **z**              | 向上                                  |
| **ω（angular.z）** | 绕 z 轴角速度，**逆时针为正**（俯视） |
| **r**              | 轮子半径 (m)                          |
| **Lx**             | 半轴距：中心到前/后轴的距离 (m)       |
| **Ly**             | 半轮距：中心到左/右轮的距离 (m)       |
| **R = Lx + Ly**    | 旋转耦合系数，常出现在公式里          |

**重要：** 辊子安装是 X 型还是 O 型、URDF 里 joint 正方向，都会让公式 **± 号** 不同。下面用的是 RoboMaster / 本题最常见的 X 型约定；**实现前必须用 URDF 和 `rostopic pub` 单轴验证方向**。

---

## 四、用到的数学知识

| 数学                            | 用在哪                                             |
| ------------------------------- | -------------------------------------------------- |
| **平面向量分解**                | 把速度投影到辊子方向                               |
| **三角函数 sin/cos(45°)=±√2/2** | 辊子 45° 布置                                      |
| **刚体平面运动**                | 底盘上任意一点速度 = 中心速度 + 旋转带来的切向速度 |
| **线性方程组 / 矩阵**           | 四轮速度 ↔ 三自由度底盘速度                        |
| **矩阵求逆（或伪逆）**          | FK 是 IK 的逆问题                                  |
| **数值积分（欧拉法）**          | 速度 → 位姿，做里程计                              |
| **坐标旋转**                    | 把 base_link 速度变换到 odom 系                    |

不需要：复杂优化、微分方程求解析解、高阶数值方法（欧拉积分足够）。

---

## 五、几何推导思路（单轮 → 四轮）

### 5.1 刚体上某点的速度

底盘中心速度为 (vx, vy)，绕中心角速度为 ω。  
距中心为 (xᵢ, yᵢ) 的轮子中心，在地面上的速度（平面刚体公式）：

\[
\begin{cases}
v_{x,i} = v_x - \omega \cdot y_i \\
v_{y,i} = v_y + \omega \cdot x_i
\end{cases}
\]

- 旋转项 \(-\omega y_i\)：点在中心上方（y>0）时，逆时针转会给一个向左的 x 分量  
- \(+\omega x_i\)：点在中心前方（x>0）时，逆时针转会给一个向上的 y 分量  

### 5.2 麦轮约束：速度沿辊子方向

每个麦轮只能沿**辊子方向**传递有效速度。X 型布置下，四个轮的辊子方向大致为：

| 轮子    | 位置 (xᵢ, yᵢ) | 辊子方向（单位向量）        |
| ------- | ------------- | --------------------------- |
| 左前 FL | (+Lx, +Ly)    | 大致 (-1, -1) 归一化 → 135° |
| 右前 FR | (+Lx, -Ly)    | 大致 (+1, -1) 归一化        |
| 左后 BL | (-Lx, +Ly)    | 大致 (+1, +1) 归一化        |
| 右后 BR | (-Lx, -Ly)    | 大致 (-1, +1) 归一化        |

轮子 **角速度 ωᵢ** 与接触点 **线速度 vᵢ** 的关系（滚动无滑移假设）：

\[
v_i = \omega_i \cdot r
\]

该线速度方向沿辊子方向，其大小等于轮心处底盘速度在辊子方向上的**投影**。

对 FL 轮（x=Lx, y=Ly），投影到辊子方向 (-1,-1)/√2，化简后（吸收 √2 到系数里，与辊子安装方式合并）得到常见形式：

\[
\omega_{fl} \cdot r = v_x - v_y - (L_x + L_y)\,\omega
\]

同理可得四轮：

\[
\boxed{
\begin{aligned}
\omega_{fl} &= \dfrac{v_x - v_y - R\,\omega}{r} \\
\omega_{fr} &= \dfrac{v_x + v_y + R\,\omega}{r} \\
\omega_{bl} &= \dfrac{v_x + v_y - R\,\omega}{r} \\
\omega_{br} &= \dfrac{v_x - v_y + R\,\omega}{r}
\end{aligned}
}
\]

其中 **R = Lx + Ly**。

这就是 **IK 结论**（本题最常用的 X 型四麦轮形式）。

### 5.3 手算验证（建立直觉）

设 r=1, R=1，只看相对比例：

| 运动         | (vx, vy, ω) | 四轮 ω                     | 现象                 |
| ------------ | ----------- | -------------------------- | -------------------- |
| 前进         | (1, 0, 0)   | 全 +1                      | 四轮同向 → 前进      |
| 左平移       | (0, 1, 0)   | fl:-1, fr:+1, bl:+1, br:-1 | 对角反向 → 横移      |
| 原地逆时针转 | (0, 0, 1)   | fl:-1, fr:+1, bl:-1, br:+1 | 绕中心旋转           |
| 右前斜移     | (1, 1, 0)   | fl:0, fr:+2, bl:+2, br:0   | 部分轮不动、部分加速 |

---

## 六、矩阵形式（算法实现用）

### 6.1 逆运动学 IK（3 → 4）

\[
\begin{bmatrix} \omega_{fl} \\ \omega_{fr} \\ \omega_{bl} \\ \omega_{br} \end{bmatrix}
= \frac{1}{r}
\begin{bmatrix}
 1 & -1 & -R \\
 1 &  1 &  R \\
 1 &  1 & -R \\
 1 & -1 &  R
\end{bmatrix}
\begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix}
\]

记作：**Ω = (1/r) · M · V**

代码里就是一次 **4×3 矩阵乘 3×1 向量**，无迭代、无搜索，**O(1) 纯代数**。

### 6.2 正运动学 FK（4 → 3）

已知四轮角速度，求底盘速度，即求 **V = f(Ω)**。  
4 个方程、3 个未知数，超定系统；理想无滑移时，用 **M 的左伪逆** 或直接对 IK 式子相加消元：

\[
\boxed{
\begin{aligned}
v_x &= \frac{r}{4}(\omega_{fl} + \omega_{fr} + \omega_{bl} + \omega_{br}) \\
v_y &= \frac{r}{4}(-\omega_{fl} + \omega_{fr} + \omega_{bl} - \omega_{br}) \\
\omega &= \frac{r}{4R}(-\omega_{fl} + \omega_{fr} - \omega_{bl} + \omega_{br})
\end{aligned}
}
\]

验证：把 IK 式代入，三个式子恒成立 → FK 是 IK 的**线性逆**。

矩阵写法：

\[
\begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix}
= \frac{r}{4}
\begin{bmatrix}
 1 &  1 &  1 &  1 \\
-1 &  1 &  1 & -1 \\
-\frac{1}{R} & \frac{1}{R} & -\frac{1}{R} & \frac{1}{R}
\end{bmatrix}
\begin{bmatrix} \omega_{fl} \\ \omega_{fr} \\ \omega_{bl} \\ \omega_{br} \end{bmatrix}
\]

**算法：** 同样是固定矩阵乘法，不需要迭代。

---

## 七、从 FK 速度到里程计（位姿积分）

FK 只给出**当前时刻**的 (vx, vy, ω)，要得到 **“走了多远”** 需要对时间积分。

### 7.1 在 base_link 下积分 vs 在 odom 下积分

底盘在 base_link 下：vx 是前向，vy 是左向。  
在 **odom 世界系** 下位姿 (X, Y, θ) 时，需要把 body 速度转到 world：

\[
\begin{bmatrix} \dot{X} \\ \dot{Y} \end{bmatrix}
=
\begin{bmatrix}
 \cos\theta & -\sin\theta \\
 \sin\theta &  \cos\theta
\end{bmatrix}
\begin{bmatrix} v_x \\ v_y \end{bmatrix}
\]

\[
\dot{\theta} = \omega
\]

### 7.2 离散欧拉积分（在 `update()` 里每周期做一次）

设控制周期 Δt = `period.toSec()`：

```text
θ(k+1) = θ(k) + ω · Δt

X(k+1) = X(k) + (vx·cos(θ) - vy·sin(θ)) · Δt
Y(k+1) = Y(k) + (vx·sin(θ) + vy·cos(θ)) · Δt
```

这就是 **nav_msgs/Odometry** 里 `pose.pose.position` 和 `orientation` 的来源；`twist` 里填 FK 得到的 (vx, vy, ω)。

用到的数学：**一阶欧拉积分** + **2D 旋转矩阵**。

---

## 八、如何接到整车控制（完整控制环）

结合题目里的 ros_control，一帧 `update()` 逻辑如下：

```mermaid
flowchart TB
    A["读取 /cmd_vel<br/>(v_x_cmd, v_y_cmd, ω_cmd)"] --> B{"全局模式?"}
    B -->|是| C["tf: odom→base_link<br/>transformVector 转到 body 系"]
    B -->|否| D["直接用 body 系速度"]
    C --> D
    D --> E["IK: 算四轮期望角速度 ω_des"]
    F["读四轮实际角速度<br/>joint.getVelocity()"] --> G["PID: e = ω_des - ω_act"]
    G --> H["setCommand(力矩 τ)"]
    H --> I["Gazebo 更新物理状态"]
    F --> J["FK: 算实际 vx, vy, ω"]
    J --> K["积分 → X, Y, θ"]
    K --> L["发布 /odom + TF odom→base_link"]
```

### 各步对应题目

| 步骤             | 知识点                          | 题目  |
| ---------------- | ------------------------------- | ----- |
| 读 cmd_vel       | ROS 订阅、`geometry_msgs/Twist` | 选做5 |
| IK               | 上面 4 个公式                   | 选做5 |
| PID              | e = ω_des - ω_act → τ           | 选做4 |
| getVelocity + FK | 上面 3 个公式                   | 选做6 |
| 积分 + 发布      | Odometry、TF                    | 选做6 |
| TF 变换 cmd      | transformVector                 | 选做7 |

### 为什么需要 PID，不能 IK 完直接 setCommand？

- IK 输出的是 **期望角速度** ω_des  
- `EffortJointInterface` 的 `setCommand` 要的是 **力矩 τ**  
- 仿真/真实电机不会自动把“目标转速”变成“刚好那个转速”  

所以：**IK 给目标 → PID 闭环跟踪 → 输出力矩**。  
FK 读回的实际轮速，既给 PID 做反馈，又给里程计做观测。

---

## 九、推导与实现的对应关系

| 推导阶段               | 你代码里写什么                                         |
| ---------------------- | ------------------------------------------------------ |
| 定 URDF 参数 r, Lx, Ly | yaml 配置 + 与 URDF 核对                               |
| IK 公式                | `update()` 开头，cmd_vel → ω_des[4]                    |
| PID                    | 四个 `control_toolbox::Pid`，输入 e_i，输出 τ_i        |
| FK 公式                | `getVelocity()` → vx, vy, ω                            |
| 积分                   | 成员变量 x_, y_, theta_ 累加                           |
| 发布                   | `nav_msgs/Odometry` publisher + `TransformBroadcaster` |

伪代码骨架：

```cpp
void update(const ros::Time& time, const ros::Duration& period) {
  double dt = period.toSec();

  // 1. 取指令 (可能做 TF 变换)
  double vx = cmd_.linear.x, vy = cmd_.linear.y, w = cmd_.angular.z;

  // 2. IK
  double w_fl_des = (vx - vy - R*w) / r;
  double w_fr_des = (vx + vy + R*w) / r;
  double w_bl_des = (vx + vy - R*w) / r;
  double w_br_des = (vx - vy + R*w) / r;

  // 3. 读实际 + PID + 出力矩
  double w_fl = front_left_joint_.getVelocity();
  double tau_fl = pid_fl_.computeCommand(w_fl_des - w_fl, dt);
  front_left_joint_.setCommand(tau_fl);
  // ... 其余三轮同理

  // 4. FK
  double vx_act = r/4.0 * (w_fl + w_fr + w_bl + w_br);
  double vy_act = r/4.0 * (-w_fl + w_fr + w_bl - w_br);
  double w_act  = r/(4.0*R) * (-w_fl + w_fr - w_bl + w_br);

  // 5. 积分 + 发 odom / tf
  theta_ += w_act * dt;
  x_ += (vx_act*cos(theta_) - vy_act*sin(theta_)) * dt;
  y_ += (vx_act*sin(theta_) + vy_act*cos(theta_)) * dt;
}
```

---

## 十、常见坑（和数学/符号有关）

1. **Lx、Ly 定义不一致**  
   有的是“全长/全宽”，有的是“半长/半宽”。公式里用的是 **半距**，URDF 要除以 2。

2. **角速度单位**  
   ROS 用 **rad/s**，不是 rpm。`getVelocity()` 一般是 rad/s。

3. **符号与 URDF joint 轴方向相反**  
   若前进时某轮读数为负，IK 输出或 FK 输入要对该轮 **取反**。

4. **滑移**  
   FK 假设无滑移；Gazebo 里会有误差，四轮 FK 可平均或滤波，不必上复杂算法。

5. **全局 cmd_vel（选做7）**  
   IK 仍在 **base_link** 下做；只是先把 odom 系下的 (vx, vy) **旋转变换** 到 body 系，ω 通常仍用 angular.z（或按题目要求处理）。



---

## 十一、一句话总结

- **IK**：把“整车想怎么动”(vx, vy, ω) 翻译成“四个轮子各转多快”——**控制的前半段**。  
- **FK**：把“四个轮子实际转多快”翻译回“整车实际在怎么动”——**反馈 + 里程计**。  
- **数学本质**：45° 辊子约束下的 **线性速度映射**（3 自由度 ↔ 4 轮），矩阵乘法即可；位姿靠 **欧拉积分**。  
- **整车移动**：`/cmd_vel` → IK → PID → 力矩 → 物理 → 轮速 → FK → 积分 → `/odom`，全部在 `update()` 里以固定频率执行。

如果你愿意，下一步我可以按 **rm_description 的 URDF** 帮你对一下：哪个是 FL/FR、r/Lx/Ly 具体数值、以及你的 joint 正方向是否要在公式里加负号（需要看到 URDF 或你 clone 后的路径）。