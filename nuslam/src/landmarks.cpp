#include <chrono>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "diff_drive.hpp"
#include "geometry2d.hpp"
#include "angle.hpp"

#include "sensor_msgs/msg/laser_scan.hpp"

using turtlelib::DiffDrive;
using turtlelib::Transform2D;
using turtlelib::Vector2D;
using turtlelib::Point2D;
using turtlelib::Twist2D;
using turtlelib::WheelCoord;
using turtlelib::almost_equal;

/// \brief Node to detect landmarks and publish their relative locations
class landmarks : public rclcpp::Node
{
public:
  /// \brief Contruct node and create ROS interfaces
  landmarks()
  : Node("landmarks")
  {
    // Specify parameters

    // Get parameters

    // Create publishers

    // Create subscribers

    // Get data from 2D laser scan
    laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "laser_scan",
        10,
        std::bind(&landmarks::laser_cb, this, std::placeholders::_1)
    );
    // Create broadcasters

    // Create listeners

    // Create services

    // Create clients

    // Create timers


  }

private:
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;

  // Variables
  std::vector<float> clustered_points_;
  double last_point_;

  /// \brief Callback for laser scan msg
  void laser_cb(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    // reset points vector
    clustered_points_ = {};
    last_point_ = {};
    std::vector<float> distances = msg->ranges;
    // loop through 360 measurements, 1 per degree
    for (size_t i = 0; i < distances.size(); i++)
    {
      // RCLCPP_INFO(this->get_logger(), "distances are: %f", distances[i]);
    // group into clusters
    if (!last_point_)
    {
      last_point_ = distances[i];
    }

    if ((distances[i] != 0.0) &&(distances[i] - last_point_) < 0.001)
    {
      clustered_points_.push_back(distances[i]);
    }

    RCLCPP_INFO(this->get_logger(), "last point is:  %f", last_point_);
    last_point_ = distances[i];
    }
    
  RCLCPP_INFO(this->get_logger(), "cluster is of size: %d", clustered_points_.size());
  }
};

/// \brief main functions for spinning the node
///
/// \param argc Number of command-line arguments.
/// \param argv Command-line arguments.
/// \return Exit code (0 on normal shutdown).
///
/// Initializes ROS 2, spins the nusimulator node, then shuts down.
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<landmarks>());
  rclcpp::shutdown();
  return 0;
}