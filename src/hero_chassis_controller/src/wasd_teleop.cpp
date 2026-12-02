#include <X11/Xlib.h>
#include <X11/keysym.h>

#undef Bool
#undef True
#undef False
#undef Status
#undef None

#include <geometry_msgs/Twist.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>

#include <mutex>
#include <string>

namespace {

bool keyDown(const char keys[32], KeyCode code) {
  if (code == 0) {
    return false;
  }
  return (keys[code / 8] & (1 << (code % 8))) != 0;
}

// winner: +1 / -1 / 0
// 先按下的键是赢家，后面按的不干扰，松开后后面还按住的话直接切换
void updateWinner(bool pos, bool neg, int *winner) {
  if (*winner == 1) {
    if (!pos) {
      *winner = neg ? -1 : 0;
    }
  } else if (*winner == -1) {
    if (!neg) {
      *winner = pos ? 1 : 0;
    }
  } else if (pos != neg) {
    *winner = pos ? 1 : -1;
  }
}

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "wasd_teleop");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  Display *dpy = XOpenDisplay(nullptr);
  if (dpy == nullptr) {
    ROS_ERROR("wasd_teleop: cannot open X11 display");
    return 1;
  }

  const KeyCode kc_w = XKeysymToKeycode(dpy, XK_w);
  const KeyCode kc_s = XKeysymToKeycode(dpy, XK_s);
  const KeyCode kc_a = XKeysymToKeycode(dpy, XK_a);
  const KeyCode kc_d = XKeysymToKeycode(dpy, XK_d);
  const KeyCode kc_q = XKeysymToKeycode(dpy, XK_q);
  const KeyCode kc_e = XKeysymToKeycode(dpy, XK_e);
  const KeyCode kc_r = XKeysymToKeycode(dpy, XK_r);
  const KeyCode kc_f = XKeysymToKeycode(dpy, XK_f);
  const KeyCode kc_tab = XKeysymToKeycode(dpy, XK_Tab);

  std::string teleop_mode;
  pnh.param("mode", teleop_mode, std::string("twist"));
  if (teleop_mode != "twist" && teleop_mode != "position") {
    ROS_ERROR("wasd_teleop: mode must be 'twist' or 'position'");
    XCloseDisplay(dpy);
    return 1;
  }
  const bool position_mode = teleop_mode == "position";

  ros::Publisher cmd_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
  ros::Publisher mode_pub =
      nh.advertise<std_msgs::Bool>("/chassis_use_global_vel", 1, true);

  std::string position_command_topic =
      "/controller/single_joint_position_controller/command";
  std::string position_joint = "left_front_wheel_joint";
  double position_step = 0.1;
  nh.param("/keyboard_teleop/position_command_topic", position_command_topic,
           position_command_topic);
  nh.param("/keyboard_teleop/position_joint", position_joint, position_joint);
  nh.param("/keyboard_teleop/position_step", position_step, position_step);
  ros::Publisher position_pub =
      nh.advertise<std_msgs::Float64>(position_command_topic, 1);

  std::mutex target_mutex;
  double position_target = 0.0;
  bool position_target_ready = false;
  ros::Subscriber joint_sub = nh.subscribe<sensor_msgs::JointState>(
      "/joint_states", 1,
      [&](const sensor_msgs::JointState::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(target_mutex);
        if (position_target_ready) {
          return;
        }
        for (size_t i = 0; i < msg->name.size() && i < msg->position.size();
             ++i) {
          if (msg->name[i] == position_joint) {
            position_target = msg->position[i];
            position_target_ready = true;
            break;
          }
        }
      });

  bool use_global = false;
  nh.param("/controller/hero_chassis_controller/use_global_vel", use_global,
           false);

  std_msgs::Bool mode_msg;
  mode_msg.data = use_global;
  mode_pub.publish(mode_msg);

  int win_x = 0;
  int win_y = 0;
  int win_z = 0;
  bool ign_w = false, ign_s = false, ign_a = false, ign_d = false,
       ign_q = false, ign_e = false;
  bool tab_prev = false;
  bool r_prev = false, f_prev = false;
  bool was_moving = false;

  ros::Rate rate(50.0);
  if (position_mode) {
    ROS_INFO("wasd_teleop: position mode, R +%.3f rad, F -%.3f rad, joint %s",
             position_step, position_step, position_joint.c_str());
  } else {
    ROS_INFO("wasd_teleop: W/S A/D Q/E move, Tab toggle frame (start %s)",
             use_global ? "GLOBAL/odom" : "CHASSIS/base_link");
  }

  while (ros::ok()) {
    char keys[32] = {0};
    XQueryKeymap(dpy, keys);

    const bool raw_w = keyDown(keys, kc_w);
    const bool raw_s = keyDown(keys, kc_s);
    const bool raw_a = keyDown(keys, kc_a);
    const bool raw_d = keyDown(keys, kc_d);
    const bool raw_q = keyDown(keys, kc_q);
    const bool raw_e = keyDown(keys, kc_e);
    const bool raw_r = keyDown(keys, kc_r);
    const bool raw_f = keyDown(keys, kc_f);
    const bool raw_tab = keyDown(keys, kc_tab);

    if (position_mode) {
      if ((raw_r && !r_prev) || (raw_f && !f_prev)) {
        std::lock_guard<std::mutex> lock(target_mutex);
        if (position_target_ready) {
          position_target += raw_r && !r_prev ? position_step : -position_step;
          std_msgs::Float64 msg;
          msg.data = position_target;
          position_pub.publish(msg);
          ROS_INFO("wasd_teleop: target position %.4f rad", position_target);
        } else {
          ROS_WARN_THROTTLE(1.0, "wasd_teleop: waiting for joint state %s",
                            position_joint.c_str());
        }
      }
      r_prev = raw_r;
      f_prev = raw_f;
      ros::spinOnce();
      rate.sleep();
      continue;
    }

    if (!raw_w) {
      ign_w = false;
    }
    if (!raw_s) {
      ign_s = false;
    }
    if (!raw_a) {
      ign_a = false;
    }
    if (!raw_d) {
      ign_d = false;
    }
    if (!raw_q) {
      ign_q = false;
    }
    if (!raw_e) {
      ign_e = false;
    }

    if (raw_tab && !tab_prev) {
      use_global = !use_global;
      mode_msg.data = use_global;
      mode_pub.publish(mode_msg);
      win_x = win_y = win_z = 0;
      ign_w = raw_w;
      ign_s = raw_s;
      ign_a = raw_a;
      ign_d = raw_d;
      ign_q = raw_q;
      ign_e = raw_e;
      ROS_INFO("wasd_teleop: mode -> %s (release keys to move again)",
               use_global ? "GLOBAL/odom" : "CHASSIS/base_link");
    }
    tab_prev = raw_tab;

    updateWinner(raw_w && !ign_w, raw_s && !ign_s, &win_x);
    updateWinner(raw_a && !ign_a, raw_d && !ign_d, &win_y);
    updateWinner(raw_q && !ign_q, raw_e && !ign_e, &win_z);

    double max_vx = 0.6, max_vy = 0.6, max_vw = 1.2;
    nh.param("/controller/hero_chassis_controller/max_vel_x", max_vx, 0.6);
    nh.param("/controller/hero_chassis_controller/max_vel_y", max_vy, 0.6);
    nh.param("/controller/hero_chassis_controller/max_vel_w", max_vw, 1.2);

    geometry_msgs::Twist cmd;
    cmd.linear.x = static_cast<double>(win_x) * max_vx;
    cmd.linear.y = static_cast<double>(win_y) * max_vy;
    cmd.angular.z = static_cast<double>(win_z) * max_vw;
    // 松键后只发一次 0。空闲时持续发 0 会把 teleop_twist_keyboard 的 /cmd_vel
    // 盖掉。
    const bool moving = (win_x != 0 || win_y != 0 || win_z != 0);
    if (moving || was_moving) {
      cmd_pub.publish(cmd);
    }
    was_moving = moving;

    ros::spinOnce();
    rate.sleep();
  }

  XCloseDisplay(dpy);
  return 0;
}
