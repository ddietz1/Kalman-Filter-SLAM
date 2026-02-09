/// \file
/// \brief ros2 node for controlling the turtle in real life or rviz simulation
///
/// PARAMETERS:
///     wheel_radius(double): The radius of each wheel of the robot
///     track_width(double): The distance between each wheel on the robot
///     encoder_ticks_per_rad(double): Number of ticks of the encoder per radian
/// PUBLISHES:
///     WheelCommand msgs on the "wheel_cmd" topic
///     JointState msgs on the "joint_states" topic
/// SUBSCRIBES:
///     Twist msgs on the "cmd_vel" topic
///     SensorData msgs on the "sensor data" topic
/// SERVERS:
///
/// CLIENTS:
///

#include "diff_drive.hpp"
#include <numbers>
#include <cmath>
#include <vector>
#include <time.h>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_srvs/srv/empty.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "nuturtlebot_msgs/msg/sensor_data.hpp"
#include "nuturtlebot_msgs/msg/wheel_commands.hpp"
using namespace turtlelib;
/// \brief Class to enable control of the turtlebot
class turtle_control : public rclcpp::Node
{
public:
  turtle_control()
  : Node("nuturtle_control")
  {
    // Specify parameters
    this->declare_parameter<double>("wheel_radius");
    this->declare_parameter<double>("track_width");
    this->declare_parameter<int>("motor_cmd_max");
    this->declare_parameter<double>("motor_cmd_per_rad_sec");
    this->declare_parameter<double>("encoder_ticks_per_rad");
    this->declare_parameter<double>("collision_radius");
    

    // Create instance of Diff Drive class
    try {
      wheel_rad_ = this->get_parameter("wheel_radius").as_double();
      track_width_ = this->get_parameter("track_width").as_double();
      ticks_per_rad_ = this->get_parameter("encoder_ticks_per_rad").as_double();
    }
    // Citation Chat GPT
    catch (const rclcpp::exceptions::ParameterUninitializedException & e) {
    RCLCPP_ERROR(this->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    throw;
    // End Citation
}
    // motor_cmd_per_rad_sec = this->get_parameter("motor_cmd_per_rad_sec").as_double();
    bot_ = DiffDrive(wheel_rad_, track_width_);
        
    // Create publishers
    wheel_pub_ = this->create_publisher<nuturtlebot_msgs::msg::WheelCommands>("wheel_cmd", 10);

    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);

        // Callbacks
    auto twist_callback =
    [this](geometry_msgs::msg::Twist::SharedPtr msg) -> void {
      // publishes wheel commands to make the bot follow a certain twist
      const double x = msg->linear.x;
      const double y = msg->linear.y;
      const double omega = msg->angular.z;
      Twist2D tw{omega, x, y};
      Wheel_vel vel = bot_.compute_wheel_velocity(tw);
      nuturtlebot_msgs::msg::WheelCommands cmd;
      cmd.left_velocity = vel.left_vel / this->get_parameter("motor_cmd_per_rad_sec").as_double();
      cmd.right_velocity = vel.right_vel / this->get_parameter("motor_cmd_per_rad_sec").as_double();
      this->wheel_pub_->publish(cmd);
    };

    auto sensor_callback =
    [this](nuturtlebot_msgs::msg::SensorData::SharedPtr msg) -> void {
      // publishes joint states to provide the angle and velocity
      rclcpp::Time current_time = msg->stamp;

      // Get new wheel rotation angles
      int left_ticks = msg->left_encoder;
      int right_ticks = msg->right_encoder;


      double phi_l = static_cast<double>(left_ticks) / ticks_per_rad_; // In radians
      double phi_r = static_cast<double>(right_ticks) / ticks_per_rad_;
      RCLCPP_INFO(this->get_logger(), "left_ticks: %.6f, right_ticks: %.6f", left_ticks, right_ticks);
      WheelCoord phi = {phi_r, phi_l};

      // CITATION [7]
      if(firstrun_)
      {
        prevTime_ = current_time;
        bot_.update_config(phi);
        firstrun_ = false;
        return;
      }
      // END CITATION

      // CITATION [7]
      double dt = (current_time - prevTime_).seconds();
      RCLCPP_INFO(this->get_logger(), "dt: %.6f", dt);
      if(dt == 0.0){return;}
      // END CITATION

      WheelCoord old_phi = bot_.track_wheel_pos();
      // RCLCPP_INFO(this->get_logger(), "Old Phi - L: %.6f, R: %.6f", old_phi.left, old_phi.right);

      // Velocity in rad/sec
      double vel_r = (phi_r - old_phi.right) / dt;
      double vel_l = (phi_l - old_phi.left) / dt;

      // RCLCPP_INFO(this->get_logger(), "Vel - L: %.6f, R: %.6f", vel_l, vel_r);
      bot_.update_config(phi);
      prevTime_ = current_time;

      // Update config
      // Need a name(?), position(?), velocity(check) and effort(?)
      auto joint_state_msg = sensor_msgs::msg::JointState();
      joint_state_msg.header.stamp = this->get_clock()->now();

      // Names
      joint_state_msg.name.push_back("wheel_right_joint");
      joint_state_msg.name.push_back("wheel_left_joint");

      // Positions
      joint_state_msg.position = {phi_r, phi_l};

      // Velocities
      joint_state_msg.velocity = {vel_r, vel_l};

      // Effort(assuming zero)
      joint_state_msg.effort.push_back(0.0);
      joint_state_msg.effort.push_back(0.0);

      RCLCPP_INFO(this->get_logger(), "Publishing - Pos[R]: %.6f, Vel[R]: %.6f", 
            joint_state_msg.position[0], joint_state_msg.velocity[0]);

      this->joint_state_pub_->publish(joint_state_msg);
    };

    // Create subscribers
    twist_sub_ = this->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 10, twist_callback);

    sensor_sub_ = this->create_subscription<nuturtlebot_msgs::msg::SensorData>("sensor_data", 10, sensor_callback);
  
  }
private:
  DiffDrive bot_{0.0, 0.0};
  double wheel_rad_{0.0};
  double track_width_{0.0};
  double ticks_per_rad_{0.0};
  bool firstrun_ = true;
  rclcpp::Time prevTime_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<nuturtlebot_msgs::msg::SensorData>::SharedPtr sensor_sub_;
  rclcpp::Publisher<nuturtlebot_msgs::msg::WheelCommands>::SharedPtr wheel_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
};
/// \brief main functions for spinning the node
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<turtle_control>());
  rclcpp::shutdown();
  return 0;
}
