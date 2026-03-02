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
#include "nuslam/EKF.hpp"

#include "tf2_ros/transform_broadcaster.h"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include <unordered_map>

using turtlelib::DiffDrive;
using turtlelib::Transform2D;
using turtlelib::Vector2D;
using turtlelib::Point2D;
using turtlelib::Twist2D;
using turtlelib::WheelCoord;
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
    this->declare_parameter<double>("obstacles.r", 0.1);
    this->declare_parameter<double>("obstacles.z", 0.25);

    this->declare_parameter<double>("x0", 0.0);
    this->declare_parameter<double>("y0", 0.0);
    this->declare_parameter<double>("theta0", 0.0);
    this->declare_parameter<double>("track_width");
    this->declare_parameter<double>("wheel_radius");

    this->declare_parameter<double>("Q", 0.01); // Process noise
    this->declare_parameter<double>("R", 0.01); // sensor noise, these are independent

    // Get parameters
    Hz_ = this->get_parameter("rate").as_double();

    num_landmarks = this->get_parameter("num_landmarks").as_int();
    obs_rad = this->get_parameter("obstacles.r").as_double();
    obs_height = this->get_parameter("obstacles.z").as_double();


    x0_ = this->get_parameter("x0").as_double();
    y0_ = this->get_parameter("y0").as_double();
    theta0_ = this->get_parameter("theta0").as_double();

    try {
      wheel_rad_ = this->get_parameter("wheel_radius").as_double();
      track_width_ = this->get_parameter("track_width").as_double();
    } catch (const rclcpp::exceptions::ParameterUninitializedException & e) {
      RCLCPP_ERROR(this->get_logger(), "%s", e.what());
      rclcpp::shutdown();
      throw;
    }

    Q_val = this->get_parameter("Q").as_double();
    R_val = this->get_parameter("R").as_double();


    // Create publishers

    slam_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("slam/path", 10);

    landmark_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("slam/landmarks",
      10);

    odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("slam/odom", 10);
    // Create subscribers

    landmark_sub_ = this->create_subscription<visualization_msgs::msg::MarkerArray>(
        "/fake_sensor",
        10,
        std::bind(&nuslam::landmark_cb, this, std::placeholders::_1)
    );

    joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "joint_states",
    10,
    std::bind(
      &nuslam::joint_state_callback, this,
      std::placeholders::_1
    )
    );

    // Create broadcasters

    // publish a transform from map to odom such that map to base_footprint reflects the pose of the robot in map frame
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // Create timers

    auto period = std::chrono::duration<double>(1.0 / Hz_);

    rate_timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            std::bind(&nuslam::timer_callback, this));

    // Intialize state vector and matrices
    state_size = 3 + 2 * num_landmarks; // 2 for x and y
    robot_state_ = arma::zeros(state_size);
    P_mat_ = arma::zeros(state_size, state_size);
    P_mat_.submat(3, 3, state_size - 1, state_size - 1) =
      arma::eye(2 * num_landmarks, 2 * num_landmarks) * 1e6; // Initialize P_mat with large values to avoid singularity

    // Create 3x3 ID matrix for Q
    Q_ = arma::eye(state_size, state_size) * Q_val;
    Q_.submat(3, 3, state_size - 1, state_size - 1).zeros();

    // Create 2x2 ID matrix for R
    R_ = arma::eye(2, 2) * R_val;

    // Set initial pose in the state vector
    robot_state_[0] = x0_;
    robot_state_[1] = y0_;
    robot_state_[2] = theta0_;

    // Create Diff Drive object
    bot_ = DiffDrive{{0.0, 0.0}, {{x0_, y0_}, theta0_}, wheel_rad_, track_width_};

    // Create an EKF object
    Transform2D T{{x0_, y0_}, theta0_};
    EKF_ = std::make_unique<EKF>(T, state_size, Q_val, R_val, num_landmarks);
  }

private:
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr landmark_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr slam_path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr landmark_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;

  rclcpp::TimerBase::SharedPtr rate_timer_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  uint64_t timestep_;

  DiffDrive bot_{{0.0, 0.0}, {{0.0, 0.0}, 0.0}, 0.0, 0.0};
  std::unique_ptr<EKF> EKF_;
  double Hz_{};
  double x0_{};
  double y0_{};
  double theta0_{};
  double wheel_rad_{};
  double track_width_{};
  int num_landmarks{};
  int state_size{};
  bool firstrun_ = true;
//   std::unordered_map<int, bool> landmark_seen_;

  visualization_msgs::msg::MarkerArray arr_;
  double obs_rad;
  double obs_height;

  // Noise variables
  double Q_val{};
  double R_val{};
  arma::mat Q_;
  arma::mat R_;

  // Prediction variables


  // Intialize state vector and matrices
  arma::vec robot_state_;
  arma::mat P_mat_;

  // Path and odom variables
  std::vector<geometry_msgs::msg::PoseStamped> slam_poses_;

  void timer_callback()
  {
    mapToOdom();
  }

  void mapToOdom()
  {
    Transform2D T_map_base{{robot_state_[0], robot_state_[1]}, robot_state_[2]};

    Transform2D T_odom_base = bot_.track_bot_config();

    Transform2D T_map_odom = T_map_base * T_odom_base.inv();
    Vector2D v = T_map_odom.translation();
    double angle = T_map_odom.rotation();

    // Create transform stamped msg
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->get_clock()->now();
    t.header.frame_id = "map";
    t.child_frame_id = "odom";
    t.transform.translation.x = v.x;
    t.transform.translation.y = v.y;
    t.transform.translation.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, angle);

    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    // Get poses for slam path
    geometry_msgs::msg::PoseStamped ps;
    ps.header.stamp = this->get_clock()->now();
    ps.header.frame_id = "map";
    ps.pose.position.x = robot_state_[0];
    ps.pose.position.y = robot_state_[1];
    ps.pose.orientation.x = q.x();
    ps.pose.orientation.y = q.y();
    ps.pose.orientation.z = q.z();
    ps.pose.orientation.w = q.w();
    slam_poses_.push_back(ps);

    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    path.header.stamp = this->get_clock()->now();
    path.poses = slam_poses_;

    tf_broadcaster_->sendTransform(t);
    // tf_broadcaster_->sendTransform(t_green);
    slam_path_pub_->publish(path);
  }

  /// \brief Gets a marker array from nusim and updates the internal landmarks vector with landmark positions
  /// \param msg a Marker Array object
  void landmark_cb(const visualization_msgs::msg::MarkerArray::SharedPtr msg)
  {
    for (size_t i = 0; i < msg->markers.size(); i++) {
      visualization_msgs::msg::Marker marker = msg->markers[i];
        // Dont update if marker is deleted
      if (marker.action == visualization_msgs::msg::Marker::DELETE)
      {continue;}

      auto mx = marker.pose.position.x;
      auto my = marker.pose.position.y;
      auto r = sqrt((mx * mx) + (my * my));
      auto phi = atan2(my, mx);

        // Update landmark vector
        // Get marker id
      auto id = marker.id;

        // Publish landmark positions
        // loop through robot state vector
        // for (int i = 0; i < (3 + num_landmarks); i++)
        // {

        // }
      int lx_idx = 3 + 2 * id;
      int ly_idx = 3 + 2 * id + 1;
      visualization_msgs::msg::Marker m;
      m.header.frame_id = "map";
      m.header.stamp = this->get_clock()->now();
      m.id = id;
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.position.x = robot_state_[lx_idx];
      m.pose.position.y = robot_state_[ly_idx];
      m.pose.position.z = obs_height;
      m.scale.x = obs_rad;
      m.scale.y = obs_rad;
      m.scale.z = 0.25;
      m.color.r = 0.0;
      m.color.g = 1.0;
      m.color.b = 0.0;
      m.color.a = 1.0;
      arr_.markers.push_back(m);

      EKF_->correct(id, r, phi);
      robot_state_ = EKF_->return_pose();
    }
    landmark_pub_->publish(arr_);
    // Clear to keep duplicates out
    arr_.markers.clear();
  }

  void joint_state_callback(sensor_msgs::msg::JointState::SharedPtr msg)
  {
    WheelCoord phi = {msg->position[0], msg->position[1]}; //Right, Left

    if (firstrun_) {
      bot_.update_config(phi);
      bot_.force_config({{x0_, y0_}, theta0_});
      firstrun_ = false;
      return;
    }
    Twist2D tw = bot_.compute_body_twist(phi);

    // Predict EKF
    EKF_->predict(tw);
    robot_state_ = EKF_->return_pose();

    bot_.update_config(phi);
    Transform2D new_config = bot_.track_bot_config();

    // Create Quaternion
    tf2::Quaternion q;
    q.setRPY(0, 0, new_config.rotation());

    // Transform odom -> green/base_footprint
    geometry_msgs::msg::TransformStamped t_green;
    t_green.header.stamp = msg->header.stamp;
    t_green.header.frame_id = "odom";
    t_green.child_frame_id = "green/base_footprint";
    t_green.transform.translation.x = new_config.translation().x;
    t_green.transform.translation.y = new_config.translation().y;
    t_green.transform.translation.z = 0.0;

    t_green.transform.rotation.x = q.x();
    t_green.transform.rotation.y = q.y();
    t_green.transform.rotation.z = q.z();
    t_green.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(t_green);
  }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nuslam>());
  rclcpp::shutdown();
  return 0;
}
