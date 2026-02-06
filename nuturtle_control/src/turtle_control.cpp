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

#include "turtlelib/diff_drive.hpp"
#include <numbers>
#include <cmath>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_srvs/srv/empty.hpp"
#include "sensor_msgs/msg/JointState.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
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
    this->declare_parameter<double>("motor_cmd_max");
    this->declare_parameter<double>("motor_cmd_per_rad_sec");
    this->declare_parameter<double>("encoder_ticks_per_rad");
    this->declare_parameter<double>("collision_radius");
    /// \todo print error message if any params are not defined in the yaml file

    // Create instance of Diff Drive class
    try {
      double wheel_rad = this->get_parameter("wheel_radius").as_double();
      double track_width = this->get_parameter("track_width").as_double();
      double ticks_per_rad = this->get_parameter("encoder_ticks_per_rad").as_double();
    }
    // Citation Chat GPT
    catch (const rclcpp::exceptions::ParameterUninitializedException & e) {
    RCLCPP_ERROR(this->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    throw;
    // End Citation
}

    DiffDrive bot({0.0, 0.0}, {{0.0, 0.0}, 0.0}, wheel_rad, track_width);
        
    // Create publishers
    wheel_pub_ = this->create_publisher<nuturtlebot_msgs::msg::WheelCommands>("wheel_cmd", 10);

    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);

        // Callbacks
    auto twist_callback()
    [this](geometry_msgs::msg::Twist::SharedPtr msg) -> void {
      // publishes wheel commands to make the bot follow a certain twist
      const double x = msg->linear.x;
      const double y = msg->linear.y;
      const double omega = msg->angular.z;
      Twist2D tw{omega, x, y};
      Wheel_vel vel = bot.compute_wheel_velocity(tw);
      nuturtlebot_msgs::msg::WheelCommands cmd;
      cmd.left_velocity = vel.left;
      cmd.right_velocity = vel.right;
      this->wheel_pub_->publish(cmd);
    }

    auto sensor_callback()
    [this](nuturtlebot_msgs::msg::SensorData::SharedPtr msg) -> void {
      // publishes joint states to provide the angle and velocity
      // Get old wheel positions
      WheelCoord old_phi = bot.track_wheel_pos();

      // Get new wheel rotation angles
      int left_ticks = msg->left_encoder;
      int right_ticks = msg->right_encoder;
      double phi_l = left_ticks / ticks_per_rad; // In radians
      double phi_r = right_ticks / ticks_per_rad;
      WheelCoord phi = {phi_r, phi_l};

      // Velocity in rad/sec
      double vel_r = phi_r - old_phi.right;
      double vel_l = phi_l - old_phi.left;

      // Calculate angle
      // Convert to arc length based on wheel radius
      double arc_right = vel_r * wheel_rad;
      double arc_left = vel_l * wheel_rad;

      // Update config
      sensor_msgs::msg::JointState joint;
      // Need a name(?), position(?), velocity(check) and effort(?)
      auto joint_state_msg = sensor_msgs::msg::JointState();
      joint_state_msg.header.stamp = this->get_clock()->now();
      joint_state_msg.header.frame_id = "base_footprint";

      // Names
      joint_state_msg.name.push_back("wheel_right");
      joint_state_msg.name.push_back("wheel_left");

      // Positions
      joint_state_msg.position.push_back(phi.right);
      joint_state_msg.position.push_back(phi.left);

      // Velocities
      joint_state_msg.velocity.push_back(vel_r);
      joint_state_msg.velocity.push_back(vel_l);

      // Effort(assuming zero)
      joint_state_msg.effort.push_back(0.0);
      joint_state_msg.effort.push_back(0.0);

      this->joint_state_pub_->publish(joint_state_msg);
    }

    // Create subscribers
    twist_sub_ = this->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 10, twist_callback);

    sensor_sub_ = this->create_subscription<nuturtlebot_msgs::msg::SensorData>("sensor_data", 10, sensor_callback);
  
  }
private:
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
