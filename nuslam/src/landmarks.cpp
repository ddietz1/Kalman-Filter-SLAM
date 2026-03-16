#include <chrono>
#include <string>
#include <vector>
#include <numeric>
#include <armadillo>
#include <optional>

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

    if ((distances[i] - last_point_) < 0.1)
    {
      clustered_landmarks_[cluster_num_].push_back(distances[i]);
      // Also add the angle this particular ray came from
      clustered_landmarks_[cluster_num_].push_back(angles_[i]);
    }
    else {
      // set to new cluster number
      cluster_num_ += 1;
    }

    // RCLCPP_INFO(this->get_logger(), "last point is:  %f", last_point_);
    last_point_ = distances[i];
    }
    
  RCLCPP_INFO(this->get_logger(), "cluster is of size: %ld", clustered_landmarks_[0].size());
  RCLCPP_INFO(this->get_logger(), "cluster is of size: %ld", clustered_landmarks_[1].size());
  RCLCPP_INFO(this->get_logger(), "cluster is of size: %ld", clustered_landmarks_[2].size());
  clear_bad_clusters(clustered_landmarks_);
  for (size_t i = 0; i < clustered_landmarks_.size(); ++i)
  {
    create_points(clustered_landmarks_[i], i);
  }

  for (size_t i = 0; i < clustered_points_.size(); ++i)
  {
    if (clustered_points_[i].size() < 1)
    {
      continue;
    }
    auto circle = is_Circle(clustered_points_[i]); 
    if (circle)
    {
      RCLCPP_INFO(this->get_logger(), "This is a circle");
      auto result = computeCircle(clustered_points_[i]);
      // CITATION [19]
      if (result.has_value())
      {
        auto center = result.value();
        // END CITATION
        RCLCPP_INFO(this->get_logger(), "Center x is: %f Center y is: %f", center.x, center.y);
        /// \todo publish markers for each landmark
      }
    }
    else
    {
      RCLCPP_INFO(this->get_logger(), "This is NOT a circle");
    }
  }
  }

  // Circle Fitting Algorithm
  // CITATION [19]
  std::optional<Point2D> computeCircle(std::vector<Point2D> clustered_points)
  // END CITATION
  {
    // First find the mean of the x and y coordinates of the point cloud
    std::vector<double> x_vals;
    std::vector<double> y_vals;
    std::vector<double> x_shifted;
    std::vector<double> y_shifted;
    for (size_t i = 0; i < clustered_points.size(); i++)
    {
      x_vals.push_back(clustered_points[i].x);
      y_vals.push_back(clustered_points[i].y);
    }
    auto x_bar = calculateMean(x_vals);
    auto y_bar = calculateMean(y_vals);

    std::vector<double> z_vals;
    // Shift the coordinates so that the centroid is at the origin and compute zi
    for (size_t i = 0; i < clustered_points.size(); i++)
    {
      // Compute Z
      auto x_i = clustered_points[i].x - x_bar;
      auto y_i = clustered_points[i].y - y_bar;
      auto z_i = std::pow(x_i, 2) + std::pow(y_i, 2);
      x_shifted.push_back(x_i);
      y_shifted.push_back(y_i);
      z_vals.push_back(z_i);
    }

    // compute mean of z
    auto z_bar = calculateMean(z_vals);

    // Form a data matrix
    arma::mat Z;
    auto n = x_vals.size();
    Z = arma::zeros(n, 4);
    for (size_t i = 0; i < clustered_points.size(); i++)
    {
      Z(i, 0) = z_vals[i];
      Z(i, 1) = x_shifted[i];
      Z(i, 2) = y_shifted[i];
      Z(i, 3) = 1;
    }

    // Form a moment matrix
    arma::mat M = (1 / n) * Z.t() * Z;

    // Contraint Matrix
    arma::mat H = {
      {8*z_bar, 0, 0, 2},
      {0, 1, 0, 0},
      {0, 0, 1, 0},
      {2, 0, 0, 0}
    };

    // Inverse contraint
    arma::mat H_inv = {
      {0, 0, 0, 0.5},
      {0, 1, 0, 0},
      {0, 0, 1, 0},
      {0.5, 0, 0, -2*z_bar}
    };

    // Compute Singular Value Decomposition of matrix Z
    arma::mat U;
    arma::mat V;
    arma::vec s;
    arma::vec A;
    bool success = arma::svd(U, s, V, Z);

    if (success)
    {
      RCLCPP_INFO(this->get_logger(), "Smallest singular value is %f", s[3]);
      if (s[3] > 1e-12)
      {
        // Find the eigenvalues and eigenvectors of Q = YH-1Y
        // Y is VSIGMAV^T
        // CITATION [20]
        arma::mat sig = arma::diagmat(s);
        arma::mat Y = sig * V.t();
        // END CITATION
        arma::mat Q = Y * H_inv * Y.t();
        arma::vec eigenvals;
        arma::mat eigenvecs;
        arma::eig_sym(eigenvals, eigenvecs, Q); // Need the smallest
        // CITATION [19]
        arma::colvec A_star = eigenvecs.col(0);
        // END CITATION
        // Solve for A, YA = A_star
        A = arma::solve(Y, A_star);
      }

      else {
        // Let A be the 4th column of the V matrix
        A = V.col(3);
      }
      
      // Solve circle equation
      double a = -A[1] / (2 * A[0]);
      double b = -A[2] / (2 * A[0]);
      double R_square = (std::pow(A[1], 2) + std::pow(A[2], 2) - (4 * A[0] * A[3])) / (4 * std::pow(A[0], 2));
      // Compute radius
      double radius = sqrt(R_square);
      if ((radius < 0.01) || (radius > 4.0))
      {
        RCLCPP_INFO(this->get_logger(), "Radius too large/small, disregarding");
        // CITATION [19]
        return std::nullopt;
        // END CITATION
      }
      return Point2D{a + x_bar, b + y_bar};
    }
    else {
      return std::nullopt;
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

  /// \brief Compute mean and standard deviation of the angles between the endpoints and each point in the cluster to determine if its a circle
  /// \param cluster 
  /// \returns Vector2D containing mean and SD for a given cluster
  bool is_Circle(const std::vector<Point2D> cluster)
  {
    std::vector<double> thetas;
    PointDouble endpoints = segment_cluster(cluster);
    // Compute long arc
    Point2D p2 = endpoints.last;
    Point2D p1 = endpoints.first;
    double C = sqrt((p2.x - p1.x)*(p2.x - p1.x) + (p2.y - p1.y)* (p2.y - p1.y));
    for (size_t i = 0; i < cluster.size(); i++)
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
    // Compute mean and SD
    double mean = calculateMean(thetas);
    double SD = calculateStandardDeviation(thetas, mean);
    if ((SD < 5.55) && (mean < 250.0) && (mean > 10.0))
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
    RCLCPP_INFO(this->get_logger(), "angles vector is of size: %ld", angles_.size());
  }

  /// \brief Calcualate the standard deviation of a vector
  /// \param vect vector containing angle values
  /// \param mean mean of the vector
  /// \return Standard Deviation
  // CITATION [18]
  double calculateStandardDeviation(const std::vector<double> vect, double mean)
  {
    double standardDeviation = 0.0;
    for (size_t i = 0; i < vect.size(); ++i) {
        standardDeviation += pow(vect[i] - mean, 2);
    }

    return sqrt(standardDeviation / vect.size());
  }
  // END CITATION

  double calculateMean(const std::vector<double> vect)
  {
    double sum = std::accumulate(vect.begin(), vect.end(), 0.0);
    double mean = sum / vect.size();
    return mean;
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