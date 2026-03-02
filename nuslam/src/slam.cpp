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
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "nav_msgs/msg/path.hpp"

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
    Q_val = this->get_parameter("Q").as_double();
    R_val = this->get_parameter("R").as_double();

    
    // Create publishers

    slam_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("slam/path", 10);

    landmark_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("slam/landmarks", 10);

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

    // Intialize state vector and matrices
    // robot_state_{3, arma::fill::zeros}; // State vector initially filled with zeros
    // robot_state_previous_{3, arma::fill::zeros}; // Previous state vector
    state_size = 3 + 2 * num_landmarks; // 2 for x and y
    robot_state_ = arma::zeros(state_size);
    P_mat_ = arma::zeros(state_size, state_size);
    P_mat_.submat(3, 3, state_size-1, state_size-1) = 
        arma::eye(2*num_landmarks, 2*num_landmarks) * 1e6;
    Q_ = arma::eye(state_size, state_size) * Q_val;  // now full size
    Q_.submat(3, 3, state_size-1, state_size-1).zeros(); // landmarks have no process noise
    R_ = arma::eye(2, 2) * R_val;
    /// \todo initialize this as a diagonal with P_0_?
    // P_mat_{3, 3, arma::fill::zeros}; // covariance
    // B_mat_{3, 3, arma::fill::zeros}; // control
    // Create 3x3 ID matrix for Q

    // Create 2x2 ID matrix for R

    // Initialize P_mat with large values to avoid singularity

    // Set initial pose in the state vector
    
    robot_state_[0] = x0_;
    robot_state_[1] = y0_;
    robot_state_[2] = theta0_;

    // Create Diff Drive object
    RCLCPP_INFO(this->get_logger(), "x0 is %f", x0_);
    RCLCPP_INFO(this->get_logger(), "y0 is %f", y0_);
    RCLCPP_INFO(this->get_logger(), "theta0 is %f", theta0_);
    RCLCPP_INFO(this->get_logger(), "wheel rad is %f", wheel_rad_);
    RCLCPP_INFO(this->get_logger(), "track width is %f", track_width_);
    bot_ = DiffDrive{{0.0, 0.0}, {{x0_, y0_}, theta0_}, wheel_rad_, track_width_};
  }

private:
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr landmark_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr slam_path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr landmark_pub_;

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
  int state_size{};
  bool firstrun_ = true;
  std::unordered_map<int, bool> landmark_seen_;

  visualization_msgs::msg::MarkerArray arr_;

  // Noise variables
  double P_0_{};
  double Q_val{};
  double R_val{};
  arma::mat Q_;
  arma::mat R_;

  // Prediction variables
  

  // Intialize state vector and matrices
  arma::vec robot_state_;
  arma::mat P_mat_;
  arma::mat B_mat_ {state_size, state_size, arma::fill::zeros};

  // Path and odom variables
  std::vector<geometry_msgs::msg::PoseStamped> slam_poses_;

  void timer_callback()
  {
    // auto current_time = this->get_clock()->now();
    // std_msgs::msg::UInt64 msg;
    // msg.data = timestep_++;
    // publisher_->publish(msg);
    // RCLCPP_INFO(this->get_logger(), "P_mat: %llu", (unsigned long long)P_mat_.size());
    // RCLCPP_INFO(this->get_logger(), "B_mat: %llu", (unsigned long long)B_mat_.size());
    mapToOdom();
  }

  /// \brief Updates the state vector and covariance matrix predictions
  /// \param twist The twist of the robot at this time
  void predict(const Twist2D tw)
  {
    bool zero_angle = false;

    // Check if the Twist is zero
    if (almost_equal(tw.x, 0.0) && almost_equal(tw.omega, 0.0))
    {
        return;
    }
    // Check if new theta is zero
    if (almost_equal(tw.omega, 0.0))
    {
        zero_angle = true;
    }

    // Create linear A matrix
    arma::mat A_mat {state_size, state_size, arma::fill::zeros};
    if (zero_angle)
    {
        A_mat(0, 2) = -tw.x * std::cos(robot_state_[2]);
        A_mat(1, 2) =  tw.x * std::sin(robot_state_[2]);
        robot_state_[0] += tw.x * std::cos(robot_state_[2]);
        robot_state_[1] += tw.x * std::sin(robot_state_[2]);
    }
    else
    {
        // Begin Citation [12]
        auto theta_new = robot_state_[2] + tw.omega;
        auto Rad = tw.x / tw.omega;
        A_mat(0, 2) = Rad * (std::cos(theta_new) - std::cos(robot_state_[2]));
        A_mat(1, 2) = Rad * (std::sin(theta_new) - std::sin(robot_state_[2]));
        // End Citation
        robot_state_[0] += Rad * (std::sin(theta_new) - std::sin(robot_state_[2]));
        robot_state_[1] += Rad * (-std::cos(theta_new) + std::cos(robot_state_[2]));
        robot_state_[2] += tw.omega;
    }

    // Compute new robot state vector
    /// \todo Add the B matrix for noise
    // robot_state_ = A_mat * robot_state_;

    // Now update the covariance matrix
    P_mat_ = A_mat * P_mat_ * A_mat.t() + Q_;
  }

  /// \brief Compute Kalman gain, state, and error covariance estamates
  void correct(int id, double r, double phi)
  {
    // Get landmark index in state vector
    int lx_idx = 3 + 2 * id;
    int ly_idx = 3 + 2* id + 1;
    // Construct the H matrix, map state space to measurement space
    arma::mat H_mat {2, state_size, arma::fill::zeros};
    // Compute distance to each landmark

    if (!landmark_seen_[id])
    {
        // Add landmark to state vector
        robot_state_[lx_idx] = robot_state_[0] + r * std::cos(phi + robot_state_[2]);
        robot_state_[ly_idx] = robot_state_[1] + r * std::sin(phi + robot_state_[2]);
        landmark_seen_[id] = true;
    }

    auto dx = robot_state_[lx_idx] - robot_state_[0];
    auto dy = robot_state_[ly_idx] - robot_state_[1];
    auto dist_squared = dx*dx + dy*dy;
    auto dist = sqrt(dist_squared);
    arma::vec z = {r, phi};
    arma::vec z_hat = {dist, atan2(dy, dx) - robot_state_[2]};
    H_mat(0,0) = -dx / dist;
    H_mat(0,1) = -dy / dist;
    H_mat(0,2) = 0.0;
    H_mat(1,0) = dy / dist_squared;
    H_mat(1,1) = -dx / dist_squared;
    H_mat(1,2) = -1.0;

    // Landmark columns
    H_mat(0, lx_idx) = dx / dist;
    H_mat(0, ly_idx) = dy / dist;
    H_mat(1, lx_idx) = -dy / dist_squared;
    H_mat(1, ly_idx) = dx / dist_squared;

    // Compute Kalman Gain
    // arma::mat K_gain {3, 2, arma::fill::zeros}; // Kalman gain
    arma::mat K_gain = P_mat_ * H_mat.t() * (H_mat * P_mat_ * H_mat.t() + R_).i(); // Kalman gain

    arma::vec innovation = z - z_hat;
    innovation[1] = turtlelib::normalize_angle(innovation[1]);
    robot_state_ += K_gain * innovation;
    robot_state_[2] = turtlelib::normalize_angle(robot_state_[2]);

    /// \todo Citation Daniel Augustine
    arma::mat I = arma::eye(state_size, state_size);
    arma::mat IKH = I - K_gain * H_mat;
    P_mat_ = IKH * P_mat_ * IKH.t() + K_gain * R_ * K_gain.t();

    // for (const auto& pair : landmarks_) // Previous work
    // {
    //     auto id = pair.first;
    //     auto marker = landmarks_[id];
    //     auto dx = marker.pose.position.x - robot_state_[0];
    //     auto dy = marker.pose.position.y - robot_state_[1];
    //     auto theta = robot_state_[2];
    //     // auto expected_x = dx * std::cos(theta) + dy * std::cos(theta);
    //     // auto expected_y = -dx * std::sin(theta) + dy * std::cos(theta);
    //     // auto actual_x = marker.pose.position.x;
    //     // auto actual_y = marker.pose.position.y;
    //     auto dist = sqrt((dx*dx) + (dy*dy));
    //     auto dist_squared = ((dx*dx) + (dy*dy));
    //     // Polar sensor, we can get range and distance from the LIDAR
    //     auto phi = atan2(dy, dx);
    //     arma::vec z = {dist, phi}; // actual measurement
    //     // // Add sensor noise
    //     // arma::vec z_hat = {dist}
    //     // arma::vec z_diff = {
    //     //     actual_x - expected_x,
    //     //     actual_x - expected_y
    //     // };
    //     // Jacobian of the measurement function r = x**2 + y**2
    //     H_mat = {
    //         {dx / dist, dy / dist, 0.0},
    //         {-dy / dist_squared, dx / dist_squared, 0.0}
    //     };
    //     // Compute Kalman Gain
    //     arma::mat K_gain {3, 2, arma::fill::zeros}; // Kalman gain
    //     K_gain = P_mat_ * H_mat.t() * (H_mat * P_mat_ * H_mat.t() + R_).i();
    //     // Compute the estimate
    //     robot_state_ = robot_state_ + K_gain * (z - H_mat * robot_state_);
    //     // Compute new error covariance
    //     P_mat_ = P_mat_ - (K_gain * H_mat * P_mat_);
    //     // RCLCPP_INFO(this->get_logger(), "H_mat: %llu", (unsigned long long)H_mat.size());
    //     RCLCPP_INFO(this->get_logger(), "robot_state_ x: %f, y: %f, theta: %f",
    //         robot_state_[0], robot_state_[1], robot_state_[2]);
    // }
  } 

  void mapToOdom()
  {
    /// \todo publish constantly, if we know map->odom, we know map->base_footprint

    Transform2D T_map_base{{robot_state_[0], robot_state_[1]}, robot_state_[2]};

    Transform2D T_odom_base = bot_.track_bot_config();

    Transform2D T_map_odom = T_map_base * T_odom_base.inv();
    Vector2D v = T_map_odom.translation();
    double angle = T_map_odom.rotation();

    // Create transform stamped msg
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->get_clock()->now();
    /// \todo make these variables?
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

    // Transform map -> green/base_footprint
    geometry_msgs::msg::TransformStamped t_green;
    t_green.header.stamp = this->get_clock()->now();
    t_green.header.frame_id = "map";
    t_green.child_frame_id = "green/base_footprint";
    t_green.transform.translation.x = robot_state_[0];
    t_green.transform.translation.y = robot_state_[1];
    t_green.transform.translation.z = 0.0;

    tf2::Quaternion q_green;
    q_green.setRPY(0, 0, robot_state_[2]);
    t_green.transform.rotation.x = q_green.x();
    t_green.transform.rotation.y = q_green.y();
    t_green.transform.rotation.z = q_green.z();
    t_green.transform.rotation.w = q_green.w();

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
    tf_broadcaster_->sendTransform(t_green);
    slam_path_pub_->publish(path);
  }

  /// \brief Gets a marker array from nusim and updates the internal landmarks vector with landmark positions
  /// \param msg a Marker Array object
  void landmark_cb(const visualization_msgs::msg::MarkerArray::SharedPtr msg)
  {
    for (size_t i = 0; i < msg->markers.size(); i++)
    {
        visualization_msgs::msg::Marker marker = msg->markers[i];
        // Dont update if marker is deleted
        if (marker.action == visualization_msgs::msg::Marker::DELETE)
        {continue;}

        auto mx = marker.pose.position.x;
        auto my = marker.pose.position.y;
        auto r = sqrt((mx*mx) + (my*my));
        auto phi = atan2(my, mx);

        // Update landmark vector
        // Get marker id
        auto id = marker.id;
        // Begin Citation [12]
        //if (landmarks_.find(id) == landmarks_.end())
        // End Citation
        // {
        //     // Id already in the list, update its position in the robot frame
        //     auto lx = robot_state_[0] + r * std::cos(phi + robot_state_[2]);
        //     auto ly = robot_state_[1] + r * std::sin(phi + robot_state_[2]);
        //     landmarks_[id] = {lx, ly};
        // }
        // else 
        // {
        //     auto lx = robot_state_[0] + r * std::cos(phi + robot_state_[2]);
        //     auto ly = robot_state_[1] + r * std::sin(phi + robot_state_[2]);
        //     landmarks_[id] = {lx, ly};
        // }

        correct(id, r, phi);
        
        // Publish landmark positions
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "map";
        m.header.stamp = this->get_clock()->now();
        m.id = id;
        m.type = visualization_msgs::msg::Marker::CYLINDER;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = mx;
        m.pose.position.y = my;
        m.pose.position.z = 0.125;
        m.scale.x = 0.05;
        m.scale.y = 0.05;
        m.scale.z = 0.25;
        m.color.r = 0.0;
        m.color.g = 1.0;
        m.color.b = 0.0;
        m.color.a = 1.0;
        arr_.markers.push_back(m);
        // RCLCPP_INFO(this->get_logger(), "Landmark x is :%f", landmarks_[id].pose.position.x);
        // RCLCPP_INFO(this->get_logger(), "Landmark y is :%f", landmarks_[id].pose.position.y);
    }
    landmark_pub_->publish(arr_);
  }

  void joint_state_callback(sensor_msgs::msg::JointState::SharedPtr msg)
  {
    RCLCPP_INFO(this->get_logger(), "RAW msg position[0]: %f, position[1]: %f",
                msg->position[0], msg->position[1]);
    WheelCoord phi = {msg->position[0], msg->position[1]}; //Right, Left

    if (firstrun_) {
        bot_.update_config(phi);
        bot_.force_config({{x0_, y0_}, theta0_});
        firstrun_ = false;
        return;
    }

    RCLCPP_INFO(this->get_logger(), "After firstrun bot config: x=%f y=%f theta=%f",
    bot_.track_bot_config().translation().x,
    bot_.track_bot_config().translation().y,
    bot_.track_bot_config().rotation());

    RCLCPP_INFO(this->get_logger(), "phi.right: %f, phi.left: %f", phi.right, phi.left);
    RCLCPP_INFO(this->get_logger(), "stored wheel pos right: %f, left: %f",
                bot_.track_wheel_pos().right, bot_.track_wheel_pos().left);

    // Check bot translation and rotation
    Transform2D t = bot_.track_bot_config();
    Vector2D v = t.translation();
    double angle = t.rotation();
    RCLCPP_INFO(this->get_logger(), "In the Joint state callback");
    RCLCPP_INFO(this->get_logger(), "x and y coords are: %f and %f", v.x, v.y);
    RCLCPP_INFO(this->get_logger(), "theta is: %f", angle);

    // Get twist from updated config
    RCLCPP_INFO(this->get_logger(), "phi right: %f, phi left: %f", phi.right, phi.left);
    RCLCPP_INFO(this->get_logger(), "prev right: %f, prev left: %f", 
        bot_.track_wheel_pos().right, bot_.track_wheel_pos().left); 
    
    Twist2D tw = bot_.compute_body_twist(phi);
    bot_.update_config(phi);

    RCLCPP_INFO(this->get_logger(), "Twist x, y, theta is: %f, %f, %f", tw.x, tw.y, tw.omega);
    // Predict EKF
    predict(tw);
  }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nuslam>());
  rclcpp::shutdown();
  return 0;
}
