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
    this->declare_parameter<std::string>("robot_frame", "red/base_footprint");
    // Get parameters

    num_landmarks_ = this->get_parameter("num_landmarks").as_int();
    angle_increment_ = this->get_parameter("angle_increment").as_int();
    robot_frame_ = this->get_parameter("robot_frame").as_string();

    clustered_landmarks_.resize(num_landmarks_);
    clustered_points_.resize(num_landmarks_);
    rclcpp::QoS qos(10);
    qos.transient_local();
    auto qos_best = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    // Create publishers
    marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("landmarks", qos);

    landmark_arr_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/real_sensor", qos);
    // Create subscribers

    // Get data from 2D laser scan
    laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "laser_scan",
        qos_best,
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
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr landmark_arr_pub_;

  // Variables
  std::vector<std::vector<float>> clusters;
  Point2D last_point_;
  bool last_point_flag_ = false;
  int num_landmarks_;
  int angle_increment_;
  std::vector<float> angles_;
  std::vector<int> landmarks_;
  std::string robot_frame_;

  // Set vector for number of landmarks to hold in the vector
  std::vector<std::vector<float>> clustered_landmarks_;
  std::vector<std::vector<Point2D>> clustered_points_;

  /// \brief Callback for laser scan msg
  void laser_cb(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    int cluster_num_ = 0;
    std::vector<float> cluster;
    std::vector<Point2D> points;

    // Create Marker Array for publishing to slam.cpp
    // visualization_msgs::msg::MarkerArray landmark_arr;
    std::vector<circle> circles;
    // reset all clusters to zero
    for (size_t i = 0; i < clustered_points_.size(); i++) {
      clustered_points_[i].clear();
    }
    // reset points vector
    last_point_ = {};
    last_point_flag_ = false;
    std::vector<float> distances = msg->ranges;

    // Get a vector of 2D points from the distance measurement
    points = create_points(distances);

    // loop through points
    for (size_t i = 0; i < points.size(); i++)
    {
      if (!last_point_flag_) {
        last_point_ = {points[i].x, points[i].y};
        last_point_flag_ = true;
      }

      // compute distance to last point
      /// \todo Make this a function in circle_alg.cpp
      auto dist = sqrt(std::pow(points[i].x - last_point_.x, 2) + std::pow(points[i].y - last_point_.y, 2));
      if (dist < 0.2)
      {
        if (cluster_num_ < (int)clustered_points_.size()) {
          clustered_points_[cluster_num_].push_back(points[i]);
        }
      }
      else
      {
        cluster_num_ += 1;
      }

      // reset last point
      last_point_ = points[i];
    }

    clear_bad_clusters(clustered_points_);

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
        // Publish markers for each landmark
        publish_landmarks(circle);

        // Add circle to array
        circles.push_back(circle);
        }
        else
        {
          RCLCPP_INFO(this->get_logger(), "Circle fit failed (nullopt)");
        }
      }
      else
      {
        RCLCPP_INFO(this->get_logger(), "This is NOT a circle");
      }
    }

    RCLCPP_INFO(this->get_logger(), "Circle array size is %d", circles.size());
    publish_landmark_arr(circles);

  }

  /// \brief Convert a cluster of distances + angles to a cluster of 2D points in the robot frame
  /// \param cluster
  std::vector<Point2D> create_points(const std::vector<float> distances)
  {
    std::vector<Point2D> points;
    for (size_t i = 0; i < distances.size(); i ++) {
      auto x = distances[i] * std::cos(angles_[i]);
      auto y = distances[i] * std::sin(angles_[i]);
      Point2D p{x, y};
      points.push_back(p);
    }
    return points;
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
    marker.header.stamp = this->get_clock()->now();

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

  void publish_landmark_arr(const std::vector<circle> circles)
  {
    // Create Marker Array
    visualization_msgs::msg::MarkerArray circle_arr;
    auto stamp = this->get_clock()->now();
    for (size_t i = 0; i < circles.size(); i++)
    {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = robot_frame_; // green/base_link
      marker.ns = "/real_sensor_data";
      marker.id = i;
      marker.header.stamp = stamp;
      marker.type = visualization_msgs::msg::Marker::CYLINDER;

      marker.pose.position.x = circles[i].center.x;
      marker.pose.position.y = circles[i].center.y;
      marker.pose.position.z = 0.25;
      marker.pose.orientation.x = 0.0;
      marker.pose.orientation.y = 0.0;
      marker.pose.orientation.z = 0.0;
      marker.pose.orientation.w = 1.0;

      marker.scale.x = circles[i].radius;
      marker.scale.y = circles[i].radius;
      marker.scale.z = circles[i].radius;

      marker.color.r = 1.0f;
      marker.color.g = 0.0f;
      marker.color.b = 1.0f;
      marker.color.a = 1.0;

      circle_arr.markers.push_back(marker);
    }
  landmark_arr_pub_->publish(circle_arr);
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
