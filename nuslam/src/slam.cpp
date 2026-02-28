/// \file
/// \brief ROS2 node that runs Extended Kalman Filter SLAM

#include <chrono>
#include <string>
#include <vector>
#include <armadillo>

#include "rclcpp/rclcpp.hpp"
#include "diff_drive.hpp"
#include "geometry2d.hpp"

using turtlelib::DiffDrive;
using turtlelib::Transform2D;
using turtlelib::Vector2D;
using turtlelib::Point2D;
using turtlelib::Twist2D;

class Slam : public rclcpp::Node
{
public:
  /// \brief Construct the slam node and create ROS interfaces.
  Slam()
  : Node("Slam")
  {
    // Specify parameters

    // Create publishers

    // Create subscribers

    // Create services

    // Create clients

  }

private:
  DiffDrive bot_{0.0, 0.0};
  double wheel_rad_{0.0};
  double track_width_{0.0};
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Slam>());
  rclcpp::shutdown();
  return 0;
}
