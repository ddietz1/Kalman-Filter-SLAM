#include <chrono>
#include <string>
#include <vector>
#include <numeric>
#include <armadillo>
#include <optional>

#include "nuslam/circle_algorithm.hpp"
#include "rclcpp/rclcpp.hpp"
#include "diff_drive.hpp"
#include "geometry2d.hpp"
#include "angle.hpp"

#include "sensor_msgs/msg/laser_scan.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"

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
    this->declare_parameter<int>("angle_increment", 1);
    // Get parameters

    num_landmarks_ = this->get_parameter("num_landmarks").as_int();
    angle_increment_ = this->get_parameter("angle_increment").as_int();

    clustered_landmarks_.resize(num_landmarks_);
    clustered_points_.resize(num_landmarks_);
    rclcpp::QoS qos(10);
    qos.transient_local();
    // Create publishers
    marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("landmarks", qos);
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


    create_angles();
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;

  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;

  // Variables
  std::vector<std::vector<float>> clusters;
  double last_point_;
  int num_landmarks_;
  int angle_increment_;
  std::vector<float> angles_;

  // Set vector for number of landmarks to hold in the vector
  std::vector<std::vector<float>> clustered_landmarks_;
  std::vector<std::vector<Point2D>> clustered_points_;

  /// \brief Callback for laser scan msg
  void laser_cb(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    int cluster_num_ = 0;
    // reset all clusters to zero
    for (size_t i = 0; i < clustered_landmarks_.size(); i++) {
      clustered_landmarks_[i].clear();
    }
    // reset points vector
    last_point_ = {};
    std::vector<float> distances = msg->ranges;

    // loop through 360 measurements, 1 per degree
    for (size_t i = 0; i < distances.size(); i++) {
      // RCLCPP_INFO(this->get_logger(), "distances are: %f", distances[i]);
      // disregard zeros
      if (distances[i] == 0.0) {
        continue;
      }
    // group into clusters
      if (!last_point_) {
        last_point_ = distances[i];
      }

      if ((distances[i] - last_point_) < 0.1) {
        clustered_landmarks_[cluster_num_].push_back(distances[i]);
      // Also add the angle this particular ray came from
        clustered_landmarks_[cluster_num_].push_back(angles_[i]);
      } else {
      // set to new cluster number
        cluster_num_ += 1;
      }

    // RCLCPP_INFO(this->get_logger(), "last point is:  %f", last_point_);
      last_point_ = distances[i];
    }

    // RCLCPP_INFO(this->get_logger(), "cluster is of size: %ld", clustered_landmarks_[0].size());
    // RCLCPP_INFO(this->get_logger(), "cluster is of size: %ld", clustered_landmarks_[1].size());
    // RCLCPP_INFO(this->get_logger(), "cluster is of size: %ld", clustered_landmarks_[2].size());
    clear_bad_clusters(clustered_landmarks_);
    for (size_t i = 0; i < clustered_landmarks_.size(); ++i) {
      create_points(clustered_landmarks_[i], i);
    }

    for (size_t i = 0; i < clustered_points_.size(); ++i) {
      if (clustered_points_[i].size() < 1) {
        continue;
      }
      auto circle = is_Circle(clustered_points_[i]);
      if (circle) {
        // RCLCPP_INFO(this->get_logger(), "This is a circle");
        auto result = computeCircle(clustered_points_[i]);
      // CITATION [19]
        if (result.has_value()) {
          auto circle = result.value();
        // END CITATION
          RCLCPP_INFO(this->get_logger(), "Center x is: %f Center y is: %f Radius is: %f", circle.center.x,
            circle.center.y, circle.radius);
        /// \todo publish markers for each landmark
        publish_landmarks(circle);
        }
      } else {
        RCLCPP_INFO(this->get_logger(), "This is NOT a circle");
      }
    }
  }

  /// \brief Convert a cluster of distances + angles to a cluster of 2D points in the robot frame
  /// \param cluster
  void create_points(const std::vector<float> cluster, int cluster_num)
  {
    for (size_t i = 0; i + 1 < cluster.size(); i += 2) {
      auto x = cluster[i] * std::cos(cluster[i + 1]);
      auto y = cluster[i] * std::sin(cluster[i + 1]);
      Point2D p{x, y};
      clustered_points_[cluster_num].push_back(p);
    }
  }

  /// \brief Using angle_increment, create a vector of angle values from 0 to 2PI
  void create_angles()
  {
    for (float i = 0.0; i < (2 * M_PI); i += ((2 * M_PI / 360))) {
      angles_.push_back(i);
    }
    RCLCPP_INFO(this->get_logger(), "angles vector is of size: %ld", angles_.size());
  }

  void publish_landmarks(const circle circle)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "red/base_footprint";
    marker.ns = "sensor_data";
    marker.id = 130;
    marker.header.stamp = rclcpp::Time(0);

    marker.type = visualization_msgs::msg::Marker::CYLINDER;

    marker.pose.position.x = circle.center.x;
    marker.pose.position.y = circle.center.y;
    marker.pose.position.z = 0.25;
    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.0;
    marker.pose.orientation.z = 0.0;
    marker.pose.orientation.w = 1.0;

    marker.scale.x = circle.radius;
    marker.scale.y = circle.radius;
    marker.scale.z = circle.radius;

    marker.color.r = 1.0f;
    marker.color.g = 0.0f;
    marker.color.b = 1.0f;
    marker.color.a = 1.0;
    marker_pub_->publish(marker);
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
