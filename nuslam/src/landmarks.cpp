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

    this->declare_parameter<int>("num_landmarks", 3);
    // Get parameters

    num_landmarks_ = this->get_parameter("num_landmarks").as_int();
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
  std::vector<std::vector<float>> clusters;
  int cluster_num_{1};
  double last_point_;
  int num_landmarks_;

  /// \brief Callback for laser scan msg
  void laser_cb(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    // reset points vector
    std::vector<float> cluster_ = 
    last_point_ = {};
    std::vector<float> distances = msg->ranges;
    // loop through 360 measurements, 1 per degree
    for (size_t i = 0; i < distances.size(); i++)
    {
      // RCLCPP_INFO(this->get_logger(), "distances are: %f", distances[i]);
    // disregard zeros
    if (distances[i] == 0.0)
    {
      continue;
    }
    // group into clusters
    if (!last_point_)
    {
      last_point_ = distances[i];
    }

    if ((distances[i] - last_point_) < 0.001)
    {
      clustered_points_.push_back(distances[i]);
    }
    else {
      // sort into new cluster
    }

    RCLCPP_INFO(this->get_logger(), "last point is:  %f", last_point_);
    last_point_ = distances[i];
    }
    
  RCLCPP_INFO(this->get_logger(), "cluster is of size: %d", clustered_points_.size());
  seperate_clusters(clustered_points_)
  }

  void seperate_clusters(std::vector<float> clustered_points)
  {
    // Create a cluster for each landmark
    std::vector<float> first_cluster{};
    float last_point;
    // loop through clustered points to seperate clusters
    for (size_t i = 0; i < clustered_points.size(); i++)
    {
      if (!last_point)
      {
        last_point = clustered_points[i];
      }

      if (clustered_points[i] != 0.0 && (clustered_points[i] - last_point) < 0.001)
    }
  }

  void create_clusters()
  {
    for (int i = 0; i <= num_landmarks_; i++)
    {
      std::vector<float> cluster_[i]_;
    }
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