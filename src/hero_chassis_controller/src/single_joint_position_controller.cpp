#include "hero_chassis_controller/single_joint_position_controller.h"

#include <cmath>

#include <pluginlib/class_list_macros.hpp>

namespace hero_chassis_controller {

bool SingleJointPositionController::init(
    hardware_interface::EffortJointInterface *effort_joint_interface,
    ros::NodeHandle &root_nh, ros::NodeHandle &controller_nh) {
  (void)root_nh;

  std::string joint_name;
  if (!controller_nh.getParam("joint", joint_name)) {
    ROS_ERROR("SingleJointPositionController requires the 'joint' parameter.");
    return false;
  }

  try {
    joint_ = effort_joint_interface->getHandle(joint_name);
  } catch (const hardware_interface::HardwareInterfaceException &ex) {
    ROS_ERROR_STREAM("Could not get joint handle '" << joint_name
                      << "': " << ex.what());
    return false;
  }

  controller_nh.param("wrap_position_error", wrap_position_error_, true);
  controller_nh.param("position_deadband", position_deadband_, 0.01);
  controller_nh.param("velocity_deadband", velocity_deadband_, 0.01);
  controller_nh.param("velocity_reset_threshold",
                      velocity_reset_threshold_, 0.10);
  controller_nh.param("friction_feedforward",
                      static_friction_feedforward_, 0.20);
  controller_nh.param("static_friction_feedforward",
                      static_friction_feedforward_,
                      static_friction_feedforward_);
  controller_nh.param("kinetic_friction_feedforward",
                      kinetic_friction_feedforward_,
                      0.7 * static_friction_feedforward_);
  controller_nh.param("friction_velocity_on_threshold",
                      friction_velocity_on_threshold_, 0.10);
  controller_nh.param("friction_velocity_off_threshold",
                      friction_velocity_off_threshold_, 0.03);
  controller_nh.param("friction_feedforward_transition_time",
                      friction_feedforward_transition_time_, 0.03);
  controller_nh.param("friction_feedforward_scale",
                      friction_feedforward_scale_, 0.15);
  controller_nh.param("friction_feedforward_on_error",
                      friction_feedforward_on_error_, 0.05);
  controller_nh.param("friction_feedforward_off_error",
                      friction_feedforward_off_error_, 0.02);
  controller_nh.param("friction_feedforward_decel_scale",
                      friction_feedforward_decel_scale_, 0.5);
  controller_nh.param("target_velocity_accel_limit",
                      target_velocity_accel_limit_, 3.0);

  if (kinetic_friction_feedforward_ < 0.0 ||
      static_friction_feedforward_ < kinetic_friction_feedforward_ ||
      friction_velocity_on_threshold_ <=
          friction_velocity_off_threshold_ ||
      friction_feedforward_transition_time_ <= 0.0) {
    ROS_ERROR("Invalid friction compensation parameters.");
    return false;
  }

  if (!position_pid_.init(ros::NodeHandle(controller_nh, "position_pid"))) {
    ROS_ERROR("Failed to initialize position PID.");
    return false;
  }
  if (!velocity_pid_.init(ros::NodeHandle(controller_nh, "velocity_pid"))) {
    ROS_ERROR("Failed to initialize velocity PID.");
    return false;
  }

  command_sub_ = controller_nh.subscribe(
      "command", 1, &SingleJointPositionController::commandCallback, this);
  position_error_pub_ =
      controller_nh.advertise<std_msgs::Float64>("position_error", 1);
  target_velocity_pub_ =
      controller_nh.advertise<std_msgs::Float64>("target_velocity", 1);
  velocity_error_pub_ =
      controller_nh.advertise<std_msgs::Float64>("velocity_error", 1);
  effort_command_pub_ =
      controller_nh.advertise<std_msgs::Float64>("effort_command", 1);

  target_position_.store(joint_.getPosition(), std::memory_order_relaxed);
  return true;
}

void SingleJointPositionController::starting(const ros::Time &time) {
  (void)time;
  position_pid_.reset();
  velocity_pid_.reset();
  target_position_.store(joint_.getPosition(), std::memory_order_relaxed);
  target_velocity_ = 0.0;
  friction_feedforward_active_ = false;
  friction_moving_ = false;
  friction_feedforward_magnitude_ = static_friction_feedforward_;
  has_previous_velocity_error_ = false;
}

double SingleJointPositionController::positionError(double target,
                                                    double current) const {
  const double error = target - current;
  if (!wrap_position_error_) {
    return error;
  }
  return std::remainder(error, 2.0 * M_PI);
}

double SingleJointPositionController::slew(double current, double target,
                                           double accel, double dt) {
  if (dt <= 0.0) {
    return current;
  }
  if (accel <= 0.0) {
    return target;
  }
  const double max_change = accel * dt;
  if (target > current + max_change) {
    return current + max_change;
  }
  if (target < current - max_change) {
    return current - max_change;
  }
  return target;
}

void SingleJointPositionController::update(const ros::Time &time,
                                           const ros::Duration &period) {
  (void)time;

  const double target_position =
      target_position_.load(std::memory_order_relaxed);
  const double position_error =
      positionError(target_position, joint_.getPosition());
  const double current_velocity = joint_.getVelocity();

  if (std::fabs(position_error) <= position_deadband_) {
    if (std::fabs(current_velocity) <= velocity_deadband_) {
      target_velocity_ = 0.0;
      position_pid_.reset();
      velocity_pid_.reset();
      has_previous_velocity_error_ = false;
    } else {
      target_velocity_ =
          slew(target_velocity_, 0.0, target_velocity_accel_limit_,
               period.toSec());
    }
  } else {
    const double desired_velocity =
        position_pid_.computeCommand(position_error, period);
    target_velocity_ =
        slew(target_velocity_, desired_velocity, target_velocity_accel_limit_,
             period.toSec());
  }

  const double velocity_error = target_velocity_ - current_velocity;
  if (!friction_moving_ &&
      std::fabs(current_velocity) > friction_velocity_on_threshold_) {
    friction_moving_ = true;
  } else if (friction_moving_ &&
             std::fabs(current_velocity) < friction_velocity_off_threshold_) {
    friction_moving_ = false;
  }
  if (!friction_feedforward_active_ &&
      std::fabs(velocity_error) > friction_feedforward_on_error_) {
    friction_feedforward_active_ = true;
  } else if (friction_feedforward_active_ &&
             std::fabs(velocity_error) < friction_feedforward_off_error_) {
    friction_feedforward_active_ = false;
  }

  const double control_velocity_error =
      std::fabs(velocity_error) <= velocity_deadband_ ? 0.0 : velocity_error;
  if (has_previous_velocity_error_ && control_velocity_error != 0.0 &&
      std::fabs(control_velocity_error) > velocity_reset_threshold_ &&
      previous_velocity_error_ * control_velocity_error < 0.0) {
    velocity_pid_.reset();
  }
  const double feedback_effort =
      velocity_pid_.computeCommand(control_velocity_error, period);

  double friction_effort = 0.0;
  if (std::fabs(position_error) > position_deadband_ &&
      friction_feedforward_active_ &&
      std::fabs(target_velocity_) > velocity_deadband_ &&
      friction_feedforward_scale_ > 0.0) {
    const bool decelerating =
        std::fabs(target_velocity_) > velocity_deadband_ &&
        target_velocity_ * velocity_error < 0.0;
    const double feedforward_scale =
        decelerating ? friction_feedforward_decel_scale_ : 1.0;
    const double target_friction_feedforward =
        friction_moving_ ? kinetic_friction_feedforward_
                         : static_friction_feedforward_;
    const double transition_alpha =
        period.toSec() /
        (friction_feedforward_transition_time_ + period.toSec());
    friction_feedforward_magnitude_ +=
        transition_alpha *
        (target_friction_feedforward - friction_feedforward_magnitude_);
    friction_effort =
        feedforward_scale * friction_feedforward_magnitude_ *
        std::tanh(target_velocity_ / friction_feedforward_scale_);
  } else {
    friction_feedforward_magnitude_ = friction_moving_
                                          ? kinetic_friction_feedforward_
                                          : static_friction_feedforward_;
  }
  const double effort = feedback_effort + friction_effort;
  joint_.setCommand(effort);

  std_msgs::Float64 msg;
  msg.data = position_error;
  position_error_pub_.publish(msg);
  msg.data = target_velocity_;
  target_velocity_pub_.publish(msg);
  msg.data = velocity_error;
  velocity_error_pub_.publish(msg);
  msg.data = effort;
  effort_command_pub_.publish(msg);
  previous_velocity_error_ = control_velocity_error;
  has_previous_velocity_error_ = control_velocity_error != 0.0;
}

void SingleJointPositionController::commandCallback(
    const std_msgs::Float64::ConstPtr &msg) {
  target_position_.store(msg->data, std::memory_order_relaxed);
}

}  // namespace hero_chassis_controller

PLUGINLIB_EXPORT_CLASS(
    hero_chassis_controller::SingleJointPositionController,
    controller_interface::ControllerBase)
