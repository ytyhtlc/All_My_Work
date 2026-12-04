#ifndef HERO_CHASSIS_CONTROLLER_SINGLE_JOINT_POSITION_CONTROLLER_H
#define HERO_CHASSIS_CONTROLLER_SINGLE_JOINT_POSITION_CONTROLLER_H

#include <control_toolbox/pid.h>
#include <controller_interface/controller.h>
#include <hardware_interface/joint_command_interface.h>
#include <ros/ros.h>
#include <std_msgs/Float64.h>

#include <atomic>
#include <string>

namespace hero_chassis_controller {

class SingleJointPositionController
    : public controller_interface::Controller<
          hardware_interface::EffortJointInterface> {
 public:
  bool init(hardware_interface::EffortJointInterface *effort_joint_interface,
            ros::NodeHandle &root_nh, ros::NodeHandle &controller_nh) override;
  void starting(const ros::Time &time) override;
  void update(const ros::Time &time, const ros::Duration &period) override;

 private:
  void commandCallback(const std_msgs::Float64::ConstPtr &msg);
  double positionError(double target, double current) const;
  static double slew(double current, double target, double accel, double dt);

  hardware_interface::JointHandle joint_;
  ros::Subscriber command_sub_;
  ros::Publisher position_error_pub_;
  ros::Publisher target_velocity_pub_;
  ros::Publisher velocity_error_pub_;
  ros::Publisher effort_command_pub_;

  control_toolbox::Pid position_pid_;
  control_toolbox::Pid velocity_pid_;

  std::atomic<double> target_position_{0.0};
  double target_velocity_{0.0};
  double position_deadband_{0.01};
  double velocity_deadband_{0.01};
  double velocity_reset_threshold_{0.10};
  double static_friction_feedforward_{0.20};
  double kinetic_friction_feedforward_{0.14};
  double friction_velocity_on_threshold_{0.10};
  double friction_velocity_off_threshold_{0.03};
  double friction_feedforward_transition_time_{0.03};
  double friction_feedforward_magnitude_{0.0};
  double friction_feedforward_scale_{0.15};
  double friction_feedforward_on_error_{0.05};
  double friction_feedforward_off_error_{0.02};
  double friction_feedforward_decel_scale_{0.5};
  double target_velocity_accel_limit_{3.0};
  double previous_velocity_error_{0.0};
  bool friction_feedforward_active_{false};
  bool friction_moving_{false};
  bool has_previous_velocity_error_{false};
  bool wrap_position_error_{true};
};

}  // namespace hero_chassis_controller

#endif
