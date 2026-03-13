#include <chrono>
#include <string>
#include <vector>
#include <numeric>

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

struct PointDouble {
  Point2D first;
  Point2D last;
};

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


    create_angles();
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;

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
      // Also add the angle this particular ray came from
      clustered_landmarks_[cluster_num_].push_back(angles_[i]);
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
  for (int i = 0; i < clustered_landmarks_.size(); ++i)
  {
    create_points(clustered_landmarks_[i], i);
  }

  for (int i = 0; i < clustered_points_.size(); ++i)
  {
    if (clustered_points_[i].size() < 1)
    {
      continue;
    }
    auto circle = compute_cluster(clustered_points_[i]); 
    if (circle)
    {
      RCLCPP_INFO(this->get_logger(), "This is a circle");
    }
    else
    {
      RCLCPP_INFO(this->get_logger(), "This is NOT a circle");
    }
  }
  }

  void clear_bad_clusters(std::vector<std::vector<float>> & clustered_points)
  {
    // loop through clustered points to reject ones that are too small
    for (size_t i = 0; i < clustered_points.size(); i++)
    {
      if (clustered_points[i].empty())
      {
        continue;
      }
      if (clustered_points[i].size() < 6) // 6 since the vector contains angles and distances
      {
        clustered_points[i].clear();
        RCLCPP_INFO(this->get_logger(), "Rejecting cluster.");
      }
    }
  }

  /// \brief Convert a cluster of distances + angles to a cluster of 2D points in the robot frame
  /// \param cluster 
  void create_points(const std::vector<float> cluster, int cluster_num)
  {
    for (size_t i = 0; i + 1 < cluster.size(); i+=2)
    {
      auto x = cluster[i] * std::cos(cluster[i+1]);
      auto y = cluster[i] * std::sin(cluster[i+1]);
      Point2D p{x, y};
      clustered_points_[cluster_num].push_back(p);
    }
  }

  /// \brief Compute mean and standard deviation of the angles between the endpoints and each point in the cluster
  /// \param cluster 
  /// \returns Vector2D containing mean and SD for a given cluster
  bool compute_cluster(const std::vector<Point2D> cluster)
  {
    std::vector<double> thetas;
    PointDouble endpoints = segment_cluster(cluster);
    // Compute long arc
    Point2D p2 = endpoints.last;
    Point2D p1 = endpoints.first;
    double C = sqrt((p2.x - p1.x)*(p2.x - p1.x) + (p2.y - p1.y)* (p2.y - p1.y));
    for (int i = 0; i < cluster.size(); i++)
    {
      // Compute angle between endpoints and point using law of cosines
      Point2D p = cluster[i];
      // angle between p and p1
      double a = sqrt((p.x - p1.x)*(p.x - p1.x) + (p.y - p1.y)*(p.y - p1.y));
      // angle between p and p2
      double b = sqrt((p.x - p2.x)*(p.x - p2.x) + (p.y - p2.y)*(p.y - p2.y));
      // compute angle
      double theta = std::acos((C*C) - (a*a) - (b*b) + 2*a*b) * (180.0 / M_PI); // degrees
      thetas.push_back(theta);
    }
    // Compute mean
    double sum = std::accumulate(thetas.begin(), thetas.end(), 0.0);
    double mean = sum / thetas.size();
    double SD = calculateStandardDeviation(thetas, mean);
    if ((SD < 0.15) && (mean < 135.0) && (mean > 90.0))
    {
      return true;
    }
    return false;
  }

  /// \brief Locate and return the endpoints of a given cluster
  /// \param cluster std::vector of laserScan distances
  /// \return Vector2D containing the first and last points in the cluster
  PointDouble segment_cluster(const std::vector<Point2D> cluster)
  {
    return {cluster.front(), cluster.back()};
  }

  /// \brief Using angle_increment, create a vector of angle values from 0 to 2PI
  void create_angles()
  {
    for (float i = 0.0; i < (2* M_PI); i += ((2*M_PI / 360)))
    {
      angles_.push_back(i);
    }
    RCLCPP_INFO(this->get_logger(), "angles vector is of size: %d", angles_.size());
  }

  /// \brief Calcualate the standard deviation of a vector
  /// \param vect vector containing angle values
  /// \param mean mean of the vector
  /// \return Standard Deviation
  // CITATION [18]
  double calculateStandardDeviation(const std::vector<double> vect, double mean)
  {
    double standardDeviation = 0.0;
    for (int i = 0; i < vect.size(); ++i) {
        standardDeviation += pow(vect[i] - mean, 2);
    }

    return sqrt(standardDeviation / vect.size());
  }
  // END CITATION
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