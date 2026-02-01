/// \file
/// \brief ros2 node for controlling the turtle in real life or rviz simulation
///
/// PARAMETERS:
///
/// PUBLISHES:
///
/// SUBSCRIBES:
///
/// SERVERS:
///
/// CLIENTS:
///

#include "diff_drive.hpp"
#include <numbers>
#include <cmath>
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
#include "nuturtlebot_msgs/msg/SensorData.hpp"
#include "nuturtlebot_msgs/msg/WheelCommands.hpp"

/// \brief Class to enable control of the turtlebot
class turtle_control : public rclcpp::Node
{
public:
  turtle_control()ggjhjhhhhkh
  : Node("nuturtle_control")
  {
    // Specify parameters
    this->declare_parameter<double>("wheel_radius", 0.033);
    this->declare_parameter<double>("track_width", 0.16);
    this->declare_parameter<double>("motor_cmd_max", 265);
    this->declare_parameter<double>("motor_cmd_per_rad_sec", 0.024);
    this->declare_parameter<double>("encoder_ticks_per_rad", 6.28);
    this->declare_parameter<double>("collision_radius", 0.11);
    /// \todo print error message if any params are not defined in the yaml file

    // Create subscribers
    twist_sub_ = this->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 10, twist_callback);

    sensor_sub_ = this->create_subscription<nuturtlebot_msgs/msg/SensorData>("sensor_data", 10, sensor_callback);
    
    // Create publishers
    wheel_pub_ = this->create_publisher<nuturtlebot_msgs/msg/WheelCommands>("wheel_cmd", 10);

    joint_state_pub_ = this->create_publisher<sensor_msgs/msg/JointState>("joint_states", 10);
    
    // Callbacks
    auto twist_callback()
    {

    }
    auto sensor_callback()
    {

    }
  }
private:
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<nuturtlebot_msgs/msg/SensorData>::SharedPtr sensor_sub_;
  rclcpp::Publisher<nuturtlebot_msgs/msg/WheelCommands>::SharedPtr wheel_pub_;
  rclcpp::Publisher<sensor_msgs/msg/JointState>::SharedPtr joint_state_pub_;
}
