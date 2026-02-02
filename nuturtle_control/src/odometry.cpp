/// \file
/// \brief ros2 node for controlling the turtle in real life or rviz simulation
///
/// PARAMETERS:
///
/// PUBLISHES:
/// Odometry msg
/// SUBSCRIBES:
/// Joint State msg
/// SERVERS:
///
/// CLIENTS:
///

#include "diff_drive.hpp"
#include <numbers>
#include <cmath>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

class odometry : public rclcpp::Node
{
public:
  odometry()
  : Node("odometry")
  {
    // Specify parameters
    this->declare_parameter<double>("body_id", "base_footprint");
    this->declare_parameter<double>("odom_id", "odom");
    this->declare_parameter<double>("wheel_left");
    this->declare_parameter<double>("wheel_right");
  }

  try {
    std::string wheel_left = this->get_parameter("wheel_left").as_string();
    std::string wheel_right = this->get_parameter("wheel_right").as_string();
  }
  catch (const rclcpp::exceptions::ParameterUninitializedException & e) {
    RCLCPP_ERROR(this->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    throw;
  }
}