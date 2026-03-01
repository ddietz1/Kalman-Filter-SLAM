/// \file
/// \brief ROS2 node that runs Extended Kalman Filter SLAM

#include <chrono>
#include <string>
#include <vector>
#include <armadillo>

#include "rclcpp/rclcpp.hpp"
#include "diff_drive.hpp"
#include "geometry2d.hpp"
#include "angle.hpp"

#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <unordered_map>

using turtlelib::DiffDrive;
using turtlelib::Transform2D;
using turtlelib::Vector2D;
using turtlelib::Point2D;
using turtlelib::Twist2D;
using turtlelib::almost_equal;

class nuslam : public rclcpp::Node
{
public:
  /// \brief Construct the slam node and create ROS interfaces.
  nuslam()
  : Node("nuslam"), timestep_(0)
  {
    // Specify parameters
    this->declare_parameter<double>("rate", 100.0);
    
    this->declare_parameter<int>("num_landmarks", 3);

    this->declare_parameter<double>("x0", 0.0);
    this->declare_parameter<double>("y0", 0.0);
    this->declare_parameter<double>("theta0", 0.0);
    this->declare_parameter<double>("track_width");
    this->declare_parameter<double>("wheel_radius");

    this->declare_parameter<double>("P_0", 0.01); // Initial Process Noise covariance
    this->declare_parameter<double>("Q", 0.01); // Process noise
    this->declare_parameter<double>("R", 0.01); // sensor noise, these are independent

    // Get parameters
    Hz_ = this->get_parameter("rate").as_double();

    num_landmarks = this->get_parameter("num_landmarks").as_int();

    x0_ = this->get_parameter("x0").as_double();
    y0_ = this->get_parameter("y0").as_double();
    theta0_ = this->get_parameter("theta0").as_double();

    try {
      wheel_rad_ = this->get_parameter("wheel_radius").as_double();
      track_width_ = this->get_parameter("track_width").as_double();
    }
    catch (const rclcpp::exceptions::ParameterUninitializedException & e) {
      RCLCPP_ERROR(this->get_logger(), "%s", e.what());
      rclcpp::shutdown();
      throw;
    }

    P_0_ = this->get_parameter("P_0").as_double();
    Q_ = this->get_parameter("Q").as_double();
    R_ = this->get_parameter("R").as_double();

    
    // Create publishers

    // Create subscribers

    landmark_sub_ = this->create_subscription<visualization_msgs::msg::MarkerArray>(
        "/fake_sensor",
        10,
        std::bind(&nuslam::landmark_cb, this, std::placeholders::_1)
    );

    // Create services

    // Create clients

    // Create broadcasters

    // publish a transform from map to odom such that map to base_footprint reflects the pose of the robot in map frame
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // Create timers

    auto period = std::chrono::duration<double>(1.0 / Hz_);

    rate_timer_ =this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            std::bind(&nuslam::timer_callback, this));

    // Calculate size of state vector(x,y,theta + number of landmarks * 2 for x and y coordinate)
    int state_size = 3 + (2 * num_landmarks);

    // Intialize state vector and matrices
    arma::vec robot_state_(state_size, arma::fill::zeros); // State vector initially filled with zeros
    arma::vec robot_state_previous_(state_size, arma::fill::zeros); // Previous state vector

    /// \todo initialize this as a diagonal with P_0_?
    arma::mat P_mat_(state_size, state_size, arma::fill::zeros); // covariance
    arma::mat A_mat_(state_size, state_size, arma::fill::zeros); // state transition
    arma::mat B_mat_(state_size, state_size, arma::fill::zeros); // control
    arma::mat H_mat_(state_size, state_size, arma::fill::zeros); // measurement

    // Set initial pose in the state vector
    robot_state_[0] = x0_;
    robot_state_[1] = y0_;
    robot_state_[2] = theta0_;

    // Create Diff Drive object
    bot_ = DiffDrive{{0.0, 0.0}, {{x0_, y0_}, theta0_}, wheel_rad_, track_width_};
  }

private:
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr landmark_sub_;
  rclcpp::TimerBase::SharedPtr rate_timer_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  uint64_t timestep_;

  DiffDrive bot_{{0.0, 0.0}, {{0.0, 0.0}, 0.0}, 0.0, 0.0};
  double Hz_{};
  double x0_{};
  double y0_{};
  double theta0_{};
  double wheel_rad_{};
  double track_width_{};
  int num_landmarks{};
  std::unordered_map<int, visualization_msgs::msg::Marker> landmarks_;

  // Noise variables
  double P_0_{};
  double Q_{};
  double R_{};

  // Prediction variables
  

  // Intialize state vector and matrices
  arma::vec robot_state_;
  arma::vec robot_state_previous_;
  arma::mat P_mat_;
  arma::mat A_mat_;
  arma::mat B_mat_;
  arma::mat H_mat_;
  double K_gain{}; // Kalman gain

  void timer_callback()
  {
    // auto current_time = this->get_clock()->now();
    // std_msgs::msg::UInt64 msg;
    // msg.data = timestep_++;
    // publisher_->publish(msg);
  }

  /// \brief Updates the state vector and covariance matrix predictions
  /// \param twist The twist of the robot at this time
  void predict(const Twist2D tw)
  {
    bool zero_angle = false;
    // Check if new theta is zero
    if (almost_equal(tw.omega, 0.0))
    {
        zero_angle = true;
    }

    // Create linear A matrix
    if (zero_angle)
    {
        A_mat_ = {
            {1.0, 0.0, -tw.x * std::sin(robot_state_[2])},
            {0.0, 1.0, tw.x * std::sin(robot_state_[2])},
            {0.0, 0.0, 0.0}
        };
    }
    else
    {
        // Begin Citation [12]
        auto theta_new = robot_state_[2] + tw.omega;
        auto Rad = tw.x / tw.omega;
        A_mat_ = {
            {1.0, 0.0, Rad * (std::cos(theta_new) - std::cos(robot_state_[2]))},
            {1.0, 0.0, Rad * (std::sin(theta_new) - std::sin(robot_state_[2]))},
            {0.0, 0.0, 0.0}
        };
        // End Citation
    }

    // Compute new robot state vector
    /// \todo Add the B matrix for noise
    robot_state_ = A_mat_ * robot_state_;

    // Now update the covariance matrix
    P_mat_ = A_mat_ * P_mat_ * A_mat_.t() + Q_;
  }

  /// \brief Compute Kalman gain, state, and error covariance estamates
  void update()
  {
    // Construct the H matrix, map state space to measurement space
    // Compute distance to each landmark
    if (landmarks_.size() < 1) // make sure its not empty
    {
        RCLCPP_WARN(this->get_logger(), "No landmarks are known!")
        return;
    }
    for (size_t i = 0; i <= landmarks_.size(); i++)
    {
        auto dx = 
    }
  } 

  void mapToOdom()
  {
    /// \todo publish constantly, if we know map->odom, we know map->base_footprint

    // Create transform stamped msg
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->get_clock()->now();
    /// \todo make these variables?
    t.header.frame_id = "map";
    t.child_frame_id = "odom";
    t.transform.translation.x = x0_;
    t.transform.translation.y = y0_;
    t.transform.translation.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, theta0_);

    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    tf_broadcaster_->sendTransform(t);
  }

  /// \brief Gets a marker array from nusim and updates the internal landmarks vector with landmark positions
  /// \param msg a Marker Array object
  void landmark_cb(const visualization_msgs::msg::MarkerArray::SharedPtr msg)
  {
    for (size_t i = 0; i <= msg->markers.size(); i++)
    {
        visualization_msgs::msg::Marker marker = msg->markers[i];
        // Dont update if marker is deleted
        if (marker.action == visualization_msgs::msg::Marker::DELETE)
        {continue;}

        // Update landmark vector
        // Get marker id
        auto id = marker.id;
        // Begin Citation [12]
        if (landmarks_.find(id) != landmarks_.end())
        // End Citation
        {
            // Id already in the list, update its position in the robot frame
            landmarks_[id] = marker;
        }
        else 
        {
            landmarks_.insert({id, marker});
        }
        // RCLCPP_INFO(this->get_logger(), "Landmark x is :%f", landmarks_[id].pose.position.x);
        // RCLCPP_INFO(this->get_logger(), "Landmark y is :%f", landmarks_[id].pose.position.y);
    }
  }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nuslam>());
  rclcpp::shutdown();
  return 0;
}
