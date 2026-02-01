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
#include "tf2/exceptions.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

/// \brief Class to enable control of the turtlebot
class turtle_control : public rclcpp::Node
{
public:
  turtle_control()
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

    
  }
}
