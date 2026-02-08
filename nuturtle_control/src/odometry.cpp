/// \file
/// \brief ros2 node tracking the odometry of the turtlebot3
///
/// PARAMETERS:
///     body_id(string): Frame ID of the base of the turtlebot3
///     odom_id(string): Frame ID of the odometry frame
///     wheel_left(string): Frame ID of the left wheel
///     wheel_right(string): Frame ID of the right wheel
///     wheel_rad(double): Radius of the wheels
///     track_width(double): Distance between wheels
/// PUBLISHES:
/// Odometry msg on the "odom" topic
/// SUBSCRIBES:
/// Joint State msg on the "joint_state" topic.
/// SERVICES:
/// 
/// CLIENTS:
///

#include "diff_drive.hpp"
#include <numbers>
#include <cmath>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Quaternion.h"
#include "nuturtle_control_interfaces/srv/config.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

class odometry : public rclcpp::Node
{
public:
  odometry()
  : Node("odometry")
  {
  // Specify parameters
  this->declare_parameter<std::string>("body_id", "base_footprint");
  this->declare_parameter<std::string>("odom_id", "odom");
  this->declare_parameter<std::string>("wheel_left");
  this->declare_parameter<std::string>("wheel_right");
  this->declare_parameter<double>("wheel_radius");
  this->declare_parameter<double>("track_width");

  // Get Parameters
  double track_width = this->get_parameter("track_width").as_double();
  double wheel_rad = this->get_parameter("wheel_radius").as_double();
  odom_id = this->get_parameter("odom_id").as_string();
  body_id = this->get_parameter("body_id").as_string();

  std::string wheel_left = this->get_parameter("wheel_left").as_string();
  if (wheel_left.empty()) {
    RCLCPP_ERROR_STREAM(get_logger(), "Left wheel parameter must be set");
    rclcpp::shutdown();
  }
  std::string wheel_right = this->get_parameter("wheel_right").as_string();
  if (wheel_right.empty()) {
    RCLCPP_ERROR_STREAM(get_logger(), "right wheel parameter must be set");
    rclcpp::shutdown();
  }

  // Create DiffDrive object
  bot = turtlelib::DiffDrive(
  turtlelib::WheelCoord{0.0, 0.0},
  turtlelib::Transform2D{turtlelib::Vector2D{0.0, 0.0}, 0.0},
  wheel_rad,
  track_width);

  // Create Broadcasters
  tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // Create Publishers
  odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);

  // Create Subscribers
  joint_sub = this->create_subscription<sensor_msgs::msg::JointState>(
    "joint_states",
    10,
    std::bind(
      &odometry::joint_state_callback, this,
      std::placeholders::_1
    )
  );

  // Create services
  initial_pose_srv = this->create_service<nuturtle_control_interfaces::srv::Config>(
    "initial_pose",
    std::bind(
      &odometry::initial_pose_callback, this,
      std::placeholders::_1,
      std::placeholders::_2
    )
  );

  // Initialize odom msg header
  odom_msg.header.frame_id = odom_id;
  odom_msg.child_frame_id = body_id;
}
private:
  turtlelib::DiffDrive bot{0.0, 0.0};
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
  // Initialize Odom msg
  nav_msgs::msg::Odometry odom_msg;
  std::string odom_id;
  std::string body_id;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub;
  rclcpp::Service<nuturtle_control_interfaces::srv::Config>::SharedPtr initial_pose_srv;

  // Create callbacks
  void initial_pose_callback(
    const std::shared_ptr<nuturtle_control_interfaces::srv::Config::Request> request,
    const std::shared_ptr<nuturtle_control_interfaces::srv::Config::Response> response
  )
  {
    RCLCPP_INFO(this->get_logger(), "Initial Pose provided");
    bot.force_config(turtlelib::Transform2D{turtlelib::Vector2D{request->x, request->y}, request->theta});
  }

  void joint_state_callback(sensor_msgs::msg::JointState::SharedPtr msg)
    {
    
    RCLCPP_INFO(this->get_logger(), "JointState Callback");
    // Update internal odometry state
    turtlelib::WheelCoord phi = {msg->position[0], msg->position[1]}; //Right, Left
    
    // Compute Twist
    turtlelib::Twist2D tw = bot.compute_body_twist(phi);

    bot.update_config(phi);
    turtlelib::Transform2D new_config = bot.track_bot_config();

    // Create Quaternion
    tf2::Quaternion q;
    q.setRPY(0, 0, new_config.rotation());

    odom_msg.header.stamp = msg->header.stamp;
    odom_msg.pose.pose.position.x = new_config.translation().x;
    odom_msg.pose.pose.position.y = new_config.translation().y;
    odom_msg.pose.pose.orientation.x = q.x();
    odom_msg.pose.pose.orientation.y = q.y();
    odom_msg.pose.pose.orientation.z = q.z();
    odom_msg.pose.pose.orientation.w = q.w();

    this->odom_pub->publish(odom_msg);

    // Broadcast tf transform
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->get_clock()->now();
    t.header.frame_id = odom_id;
    t.child_frame_id = body_id;
    t.transform.translation.x = odom_msg.pose.pose.position.x;
    t.transform.translation.y = odom_msg.pose.pose.position.y;
    t.transform.translation.z = 0.0;

    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    tf_broadcaster->sendTransform(t);
}
};
/// \brief main functions for spinning the node
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<odometry>());
  rclcpp::shutdown();
  return 0;
}