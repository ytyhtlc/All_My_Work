#include "hero_chassis_controller/hero_chassis_controller.h"

#include <boost/bind.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <mutex>

namespace hero_chassis_controller {

bool HeroChassisController::init(
    hardware_interface::EffortJointInterface *effort_joint_interface,
    ros::NodeHandle &root_nh, ros::NodeHandle &controller_nh) {
  // 从硬件接口的力矩关节接口中找到对应的关节并注册给关节句柄
  front_left_joint_ =
      effort_joint_interface->getHandle("left_front_wheel_joint");
  front_right_joint_ =
      effort_joint_interface->getHandle("right_front_wheel_joint");
  back_left_joint_ =
      effort_joint_interface->getHandle("left_back_wheel_joint");
  back_right_joint_ =
      effort_joint_interface->getHandle("right_back_wheel_joint");

  // 注册键盘控制速度订阅器
  cmd_vel_sub_ = root_nh.subscribe(
      "/cmd_vel", 1, &HeroChassisController::cmdVelCallback, this);

  // PID初始化判断
  if (!pid_fl_.init(ros::NodeHandle(controller_nh, "pid_fl")) ||
      !pid_fr_.init(ros::NodeHandle(controller_nh, "pid_fr")) ||
      !pid_br_.init(ros::NodeHandle(controller_nh, "pid_br")) ||
      !pid_bl_.init(ros::NodeHandle(controller_nh, "pid_bl"))) {
    ROS_ERROR("Failed to init  wheel PIDS");
    return false;
  }

  // 初始化ik期望和实际速度发布者和创建话题
  pub_fl_des_ = controller_nh.advertise<std_msgs::Float64>("fl/des", 1);
  pub_fl_act_ = controller_nh.advertise<std_msgs::Float64>("fl/act", 1);
  pub_fr_des_ = controller_nh.advertise<std_msgs::Float64>("fr/des", 1);
  pub_fr_act_ = controller_nh.advertise<std_msgs::Float64>("fr/act", 1);
  pub_bl_des_ = controller_nh.advertise<std_msgs::Float64>("bl/des", 1);
  pub_bl_act_ = controller_nh.advertise<std_msgs::Float64>("bl/act", 1);
  pub_br_des_ = controller_nh.advertise<std_msgs::Float64>("br/des", 1);
  pub_br_act_ = controller_nh.advertise<std_msgs::Float64>("br/act", 1);

  // 初始化odom发布和创建话题
  odom_pub_ = root_nh.advertise<nav_msgs::Odometry>("/odom", 10);

  // 获取参数服务器上的世界系参数和全局速度开关参数
  controller_nh.param("use_global_vel", use_global_vel_, false);
  controller_nh.param("global_frame", global_frame_, std::string("odom"));
  // 初始化和实例化tf订阅器
  tf_listener_.reset((new tf2_ros::TransformListener(tf_buffer_)));

  // 读取限幅相关参数
  controller_nh.param("max_vel_x", max_vel_x_, 0.6);
  controller_nh.param("max_vel_y", max_vel_y_, 0.6);
  controller_nh.param("max_vel_w", max_vel_w_, 1.2);
  controller_nh.param("max_acc_x", max_acc_x_, 1.5);
  controller_nh.param("max_acc_y", max_acc_y_, 1.5);
  controller_nh.param("max_acc_w", max_acc_w_, 3.0);

  // 初始化底盘模式订阅器
  mode_sub_ = root_nh.subscribe("/chassis_use_global_vel", 1,
                                &HeroChassisController::modeCallback, this);

  dyn_server_.reset(new dynamic_reconfigure::Server<
                    hero_chassis_controller::HeroChassisConfig>(controller_nh));
  dyn_server_->setCallback(
      boost::bind(&HeroChassisController::dynReconfigCb, this, _1, _2));

  return true;
}
// PID启动！
void HeroChassisController::starting(const ros::Time &time) {
  (void)time;
  pid_fl_.reset();
  pid_fr_.reset();
  pid_br_.reset();
  pid_bl_.reset();
  // 每次控制器running时都从原点开始
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    x_ = 0.0;
    y_ = 0.0;
    th_ = 0.0;
    vx_ = 0.0;
    vy_ = 0.0;
    wz_ = 0.0;
    cmd_last_time_ = ros::Time(0);
  }


  vx_filt_ = 0.0;
  vy_filt_ = 0.0;
  wz_filt_ = 0.0;

  last_diag_pub_time_ = ros::Time(0);
}

// 接收底盘速度消息回调
void HeroChassisController::cmdVelCallback(
    const geometry_msgs::Twist::ConstPtr &msg) {
  double vx = msg->linear.x;
  double vy = msg->linear.y;
  double wz = msg->angular.z;

  bool use_global = false;
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    use_global = use_global_vel_;
  }

  if (use_global)
  {
    geometry_msgs::Vector3Stamped vin, vout;
    vin.header.stamp = ros::Time(0);
    vin.header.frame_id = global_frame_;
    vin.vector.x = vx;
    vin.vector.y = vy;
    vin.vector.z = 0.0;

    try
    {
      vout = tf_buffer_.transform(vin, "base_link");
      vx = vout.vector.x;
      vy = vout.vector.y;
    }
    catch (const tf2::TransformException &ex)
    {
      ROS_WARN_THROTTLE(1.0, "global vel TF failed: %s; zero output", ex.what());
      vx = 0.0;
      vy = 0.0;
      wz = 0.0;
    }
  }

  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    vx_ = vx;
    vy_ = vy;
    wz_ = wz;
    cmd_last_time_ = ros::Time::now();
  }

  ROS_INFO_THROTTLE(1.0, "cmd_vel: vx=%.3f vy=%.3f wz=%.3f", vx, vy, wz);
}

// 接收速度模式回调
void HeroChassisController::modeCallback(const std_msgs::Bool::ConstPtr &msg) {
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    use_global_vel_ = msg->data;
    vx_ = 0.0;
    vy_ = 0.0;
    wz_ = 0.0;
    cmd_last_time_ = ros::Time(0);
  }

}

// 斜坡限加速度，单位period只能变化特定速度
double HeroChassisController::slew(double current, double target, double acc,
                                   double dt) {
  if (dt <= 0.0) {
    return current;
  }
  if (acc <= 0.0) {
    return target;
  }
  const double max_dv = acc * dt;
  const double err = target - current;
  if (err > max_dv) {
    return current + max_dv;
  }
  if (err < -max_dv) {
    return current - max_dv;
  }
  return target;
}

void HeroChassisController::dynReconfigCb(
    hero_chassis_controller::HeroChassisConfig &config, uint32_t level) {
  (void)level;
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    max_vel_x_ = config.max_vel_x;
    max_vel_y_ = config.max_vel_y;
    max_vel_w_ = config.max_vel_w;
    max_acc_x_ = config.max_acc_x;
    max_acc_y_ = config.max_acc_y;
    max_acc_w_ = config.max_acc_w;
  }

}

void HeroChassisController::update(const ros::Time &time,
                                   const ros::Duration &period) {
  // 创建一些只读的信息量：底盘物理，4个轮实际角速度
  const double R = lx_ + ly_;      // 两个x,y半轴距之和
  const double r = wheel_radius_;  // 麦轮半径
  // 轮轴 +Y 时，接地点材料速度朝 -x，地面把车推向 +x。IK 正速度就是关节正速度。
  const double wfl_real = front_left_joint_.getVelocity();
  const double wfr_real = front_right_joint_.getVelocity();
  const double wbl_real = back_left_joint_.getVelocity();
  const double wbr_real = back_right_joint_.getVelocity();

  //创建控制类成员的局部副本来接收共享变量
  double vx, vy, wz;
  ros::Time cmd_last_time;
  double max_vel_x, max_vel_y, max_vel_w;
  double max_acc_x, max_acc_y, max_acc_w;

  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    vx = vx_;
    vy = vy_;
    wz = wz_;
    cmd_last_time = cmd_last_time_;
    max_vel_x = max_vel_x_;
    max_vel_y = max_vel_y_;
    max_vel_w = max_vel_w_;
    max_acc_x = max_acc_x_;
    max_acc_y = max_acc_y_;
    max_acc_w = max_acc_w_;
  }

  // 判断键盘发送超时并清0目标速度
  if (cmd_last_time.isZero() ||
      (ros::Time::now() - cmd_last_time).toSec() > 0.3) {
    vx = 0.0;
    vy = 0.0;
    wz = 0.0;
  }

  vx_cmd_ = vx;
  vy_cmd_ = vy;
  wz_cmd_ = wz;

  const double dt = period.toSec();

  auto clamp_abs = [](double v, double lim) {
    if (lim <= 0.0) {
      return 0.0;
    }
    if (v > lim) {
      return lim;
    }
    if (v < -lim) {
      return -lim;
    }
    return v;
  };

  // 得到限幅后的目标速度
  vx_cmd_ = clamp_abs(vx_cmd_, max_vel_x);
  vy_cmd_ = clamp_abs(vy_cmd_, max_vel_y);
  wz_cmd_ = clamp_abs(wz_cmd_, max_vel_w);
  // 得到斜坡限加速度后的目标速度
  vx_filt_ = slew(vx_filt_, vx_cmd_, max_acc_x, dt);
  vy_filt_ = slew(vy_filt_, vy_cmd_, max_acc_y, dt);
  wz_filt_ = slew(wz_filt_, wz_cmd_, max_acc_w, dt);


  // 逆运动学IK解算+PID控制+base_link速度发布

  // IK解算出4个轮的目标速度
  w_fl_ = (vx_filt_ - vy_filt_ - R * wz_filt_) / wheel_radius_;
  w_fr_ = (vx_filt_ + vy_filt_ + R * wz_filt_) / wheel_radius_;
  w_bl_ = (vx_filt_ + vy_filt_ - R * wz_filt_) / wheel_radius_;
  w_br_ = (vx_filt_ - vy_filt_ + R * wz_filt_) / wheel_radius_;

  // 计算目标角速度与实际的误差
  const double e_fl = w_fl_ - wfl_real;
  const double e_fr = w_fr_ - wfr_real;
  const double e_bl = w_bl_ - wbl_real;
  const double e_br = w_br_ - wbr_real;

  // 输出pid计算后的力矩
  front_left_joint_.setCommand(pid_fl_.computeCommand(e_fl, period));
  front_right_joint_.setCommand(pid_fr_.computeCommand(e_fr, period));
  back_left_joint_.setCommand(pid_bl_.computeCommand(e_bl, period));
  back_right_joint_.setCommand(pid_br_.computeCommand(e_br, period));

  /// 正运动学fk+odom+tf广播部分

  // 用读取到的实际速度FK解算出底盘bask_link下的速度
  vx_body_ = r / 4.0 * (wfl_real + wfr_real + wbl_real + wbr_real);
  vy_body_ = r / 4.0 * (-wfl_real + wfr_real + wbl_real - wbr_real);
  omega_body_ = r / (4.0 * R) * (-wfl_real + wfr_real - wbl_real + wbr_real);

  // 将bask_link上的速度变换到odom固定轴上再积分出坐标
  if (dt > 0.0) {
    x_ += (vx_body_ * std::cos(th_) - vy_body_ * std::sin(th_)) * dt;
    y_ += (vx_body_ * std::sin(th_) + vy_body_ * std::cos(th_)) * dt;
    th_ += omega_body_ * dt;
  }

  //判断发布频率
  const bool publish_diag =
      last_diag_pub_time_.isZero() ||
      (time - last_diag_pub_time_).toSec() >= 0.02;  // 50 Hz

  if (publish_diag) {
    last_diag_pub_time_ = time;

    // 发布4个轮分别的期望和实际速度的消息
    std_msgs::Float64 msg;
    msg.data = w_fl_;
    pub_fl_des_.publish(msg);
    msg.data = wfl_real;
    pub_fl_act_.publish(msg);
    msg.data = w_fr_;
    pub_fr_des_.publish(msg);
    msg.data = wfr_real;
    pub_fr_act_.publish(msg);
    msg.data = w_bl_;
    pub_bl_des_.publish(msg);
    msg.data = wbl_real;
    pub_bl_act_.publish(msg);
    msg.data = w_br_;
    pub_br_des_.publish(msg);
    msg.data = wbr_real;
    pub_br_act_.publish(msg);

    // 计算四元数
    tf2::Quaternion quat;
    quat.setRPY(0.0, 0.0, th_);
    // 创建odom消息和发送
    nav_msgs::Odometry odom;
    odom.header.stamp = time;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation = tf2::toMsg(quat);
    odom.twist.twist.linear.x = vx_body_;
    odom.twist.twist.linear.y = vy_body_;
    odom.twist.twist.angular.z = omega_body_;
    odom_pub_.publish(odom);

    // 创建tf消息和广播
    geometry_msgs::TransformStamped tf_msg;
    tf_msg.header.stamp = time;
    tf_msg.header.frame_id = "odom";
    tf_msg.child_frame_id = "base_link";
    tf_msg.transform.translation.x = x_;
    tf_msg.transform.translation.y = y_;
    tf_msg.transform.translation.z = 0.0;
    tf_msg.transform.rotation = tf2::toMsg(quat);
    tf_broadcaster_.sendTransform(tf_msg);
  }


}



// 注册插件
PLUGINLIB_EXPORT_CLASS(hero_chassis_controller::HeroChassisController,
                       controller_interface::ControllerBase)

}  // namespace hero_chassis_controller
