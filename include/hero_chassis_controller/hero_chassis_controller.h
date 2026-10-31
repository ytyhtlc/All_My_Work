#ifndef HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H
#define HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H

#include <control_toolbox/pid.h>
#include <controller_interface/controller.h>
#include <geometry_msgs/Twist.h>
#include <hardware_interface/joint_command_interface.h>
#include <ros/ros.h>
#include <std_msgs/Float64.h>  //用来发ik期望与实际速度的话题消息给rgt

// 用来发TF，Odom
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_broadcaster.h>

#include <cmath>

// 全局系
#include <geometry_msgs/Vector3Stamped.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <memory>

// 键盘控制
#include <dynamic_reconfigure/server.h>
#include <hero_chassis_controller/HeroChassisConfig.h>
#include <std_msgs/Bool.h>

// 路径显示
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>

namespace hero_chassis_controller {

class HeroChassisController : public controller_interface::Controller<
                                  hardware_interface::EffortJointInterface> {
 public:
  HeroChassisController() = default;
  ~HeroChassisController() override = default;

  bool init(hardware_interface::EffortJointInterface *effort_joint_interface,
            ros::NodeHandle &root_nh, ros::NodeHandle &controller_nh) override;
  void update(const ros::Time &time, const ros::Duration &period) override;

  void starting(const ros::Time &time) override;



 private:
  // 接收速度回调
  void cmdVelCallback(const geometry_msgs::Twist::ConstPtr
                          &msg);  // 使用指向Twist消息的智能指针

  // 键盘相关回调和斜坡控制
  void modeCallback(const std_msgs::Bool::ConstPtr &msg);
  void dynReconfigCb(hero_chassis_controller::HeroChassisConfig &config,
                     uint32_t level);
  static double slew(double current, double target, double acc, double dt);

  //4个关节力矩
  hardware_interface::JointHandle front_left_joint_, front_right_joint_,
      back_left_joint_, back_right_joint_;
  // 速度订阅者<--键盘发布
  ros::Subscriber cmd_vel_sub_;

  // 期望与实际速度的发布者-->rqt_plot订阅
  ros::Publisher pub_fl_des_, pub_fl_act_;
  ros::Publisher pub_fr_des_, pub_fr_act_;
  ros::Publisher pub_bl_des_, pub_bl_act_;
  ros::Publisher pub_br_des_, pub_br_act_;

  // 接收的在base_link的底盘速度
  double vx_{0.0};
  double vy_{0.0};
  double wz_{0.0};

  // 底盘参数
  double wheel_radius_{0.07625};  // 麦轮的半径
  double lx_{0.2};                // x轴方向上的半轴距
  double ly_{0.2};                // y轴方向上的半轴距
  // 4个轮的目标角速度
  double w_fl_{0.0};
  double w_fr_{0.0};
  double w_bl_{0.0};
  double w_br_{0.0};

  // 4个轮各自的PID
  control_toolbox::Pid pid_fl_;
  control_toolbox::Pid pid_fr_;
  control_toolbox::Pid pid_bl_;
  control_toolbox::Pid pid_br_;

  // 路径发布：按位移采样，控制环外降频发送，避免把仿真线程堵住
  ros::Publisher path_pub_;
  nav_msgs::Path path_msg_;
  std::size_t path_max_poses_{8000};
  double path_sample_dist_{0.02};
  double path_pub_period_{0.05};
  ros::Time last_path_pub_time_;
  double last_path_x_{0.0};
  double last_path_y_{0.0};
  bool path_has_point_{false};

  // 创建位姿发布者和广播
  ros::Publisher odom_pub_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  // baselink上的车体速度
  double vx_body_{0.0};
  double vy_body_{0.0};
  double omega_body_{0.0};
  // 积分出来的odom位姿
  double x_{0.0};
  double y_{0.0};
  double th_{0.0};

  // 真正进IK的车体系速度
  double vx_cmd_{0.0};
  double vy_cmd_{0.0};
  double wz_cmd_{0.0};
  // 创建缓冲和listener的指针
  tf2_ros::Buffer tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  // 全局系参数
  bool use_global_vel_{false};
  std::string global_frame_{"odom"};

  ros::Subscriber mode_sub_;
  ros::Time cmd_last_time_;
  std::unique_ptr<
      dynamic_reconfigure::Server<hero_chassis_controller::HeroChassisConfig>>
      dyn_server_;

  double max_vel_x_{0.6};
  double max_vel_y_{0.6};
  double max_vel_w_{1.2};
  double max_acc_x_{1.5};
  double max_acc_y_{1.5};
  double max_acc_w_{3.0};

  double vx_filt_{0.0};
  double vy_filt_{0.0};
  double wz_filt_{0.0};
};

}  // namespace hero_chassis_controller

#endif