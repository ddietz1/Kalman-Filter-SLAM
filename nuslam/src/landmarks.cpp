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

    this->declare_parameter<int>("num_landmarks", 20);
    // Get parameters

    num_landmarks_ = this->get_parameter("num_landmarks").as_int();

    clustered_landmarks_.resize(num_landmarks_);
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
  double last_point_;
  int num_landmarks_;

  // Set vector for number of landmarks to hold in the vector
  std::vector<std::vector<float>> clustered_landmarks_;

  /// \brief Callback for laser scan msg
  void laser_cb(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    int cluster_num_ = 0;
    // reset all clusters to zero
    // for (size_t i = 0; i < clustered_landmarks_.size(); i++) {
    //     clustered_landmarks_[i].clear();
    // }
    // reset points vector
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

    if ((distances[i] - last_point_) < 0.01)
    {
      clustered_landmarks_[cluster_num_].push_back(distances[i]);
    }
    else {
      // set to new cluster number
      cluster_num_ += 1;
    }

    RCLCPP_INFO(this->get_logger(), "last point is:  %f", last_point_);
    last_point_ = distances[i];
    }
    
  RCLCPP_INFO(this->get_logger(), "cluster is of size: %d", clustered_landmarks_[0].size());
  RCLCPP_INFO(this->get_logger(), "cluster is of size: %d", clustered_landmarks_[1].size());
  RCLCPP_INFO(this->get_logger(), "cluster is of size: %d", clustered_landmarks_[2].size());
  clear_bad_clusters(clustered_landmarks_);
  }

  void clear_bad_clusters(std::vector<std::vector<float>> clustered_points)
  {
    // loop through clustered points to reject ones that are too small
    for (size_t i = 0; i < clustered_points.size(); i++)
    {
      if (clustered_points[i].size() < 3)
      {
        clustered_points[i].clear();
      }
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