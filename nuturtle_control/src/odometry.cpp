/// \file
/// \brief ROS 2 node that computes and publishes differential-drive odometry for the TurtleBot3.
///
/// This node listens to wheel joint states, uses turtlelib::DiffDrive to update the robot pose
/// via forward kinematics, publishes a nav_msgs::msg::Odometry message, and broadcasts the TF
/// transform from the odometry frame to the robot base frame. A service is provided to set the
/// initial pose of the odometry estimate.
///
/// PARAMETERS:
///   - body_id (string): Child frame ID for the robot base (e.g., "base_footprint").
///     Used as nav_msgs/Odometry child_frame_id and TF child_frame_id.
///   - odom_id (string): Odometry frame ID (e.g., "odom").
///     Used as nav_msgs/Odometry header.frame_id and TF header.frame_id.
///   - wheel_left (string): Name/ID for the left wheel joint/frame parameter.
///     Must be set (non-empty) or the node shuts down.
///   - wheel_right (string): Name/ID for the right wheel joint/frame parameter.
///     Must be set (non-empty) or the node shuts down.
///   - wheel_radius (double): Wheel radius (m) passed to turtlelib::DiffDrive.
///   - track_width (double): Track width (m) passed to turtlelib::DiffDrive.
///
/// PUBLISHES:
///   - odom (nav_msgs::msg::Odometry): Odometry estimate for the robot.
///     pose is filled from the DiffDrive configuration; header.frame_id = odom_id,
///     child_frame_id = body_id.
///
/// SUBSCRIBES:
///   - joint_states (sensor_msgs::msg::JointState): Wheel joint states.
///     This implementation uses msg->position[0] as the right wheel angle (rad) and
///     msg->position[1] as the left wheel angle (rad).
///
/// SERVICES:
///   - initial_pose (nuturtle_control_interfaces::srv::Config): Sets the initial odometry pose.
///     Request fields used:
///       - x (double): Initial x position (m)
///       - y (double): Initial y position (m)
///       - theta (double): Initial yaw (rad)
///

#include "diff_drive.hpp"
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Quaternion.h"
#include "nuturtle_control_interfaces/srv/config.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

class odometry : public rclcpp::Node
{
public:
  /// \brief Construct the odometry node and create ROS interfaces.
  ///
  /// This constructor:
  /// - Declares and reads required parameters (frame IDs, wheel geometry, wheel identifiers)
  /// - Initializes a turtlelib::DiffDrive model with the provided wheel radius and track width
  /// - Creates a TF broadcaster, odometry publisher, joint state subscriber, and initial pose service
  /// - Initializes the odometry message frame IDs (header.frame_id and child_frame_id)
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

    nav_pub_ = this->create_publisher<nav_msgs::msg::Path>("nav_msgs", 10);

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

  // Create PoseStamped array to hold poses for Path
  std::vector<geometry_msgs::msg::PoseStamped> poses_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr nav_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub;
  rclcpp::Service<nuturtle_control_interfaces::srv::Config>::SharedPtr initial_pose_srv;

  // Create callbacks
  /// \brief Service callback to set the initial odometry pose.
  ///
  /// \param request Incoming request containing x, y, and theta for the desired initial pose.
  /// \param response Outgoing response (unused by this implementation).
  ///
  /// Forces the DiffDrive internal configuration to the requested pose.
  void initial_pose_callback(
    const std::shared_ptr<nuturtle_control_interfaces::srv::Config::Request> request,
    const std::shared_ptr<nuturtle_control_interfaces::srv::Config::Response>
  )
  {
    RCLCPP_INFO(this->get_logger(), "Initial Pose provided");
    bot.force_config(turtlelib::Transform2D{turtlelib::Vector2D{request->x, request->y},
        request->theta});
  }

  /// \brief Subscriber callback that updates odometry from wheel joint states and publishes outputs.
  ///
  /// \param msg Incoming JointState message containing wheel positions (rad).
  ///
  /// This callback:
  /// - Interprets wheel angles as phi = {right, left} from msg->position[0], msg->position[1]
  /// - Computes the body twist from the wheel motion (computed but not published in this implementation)
  /// - Updates the DiffDrive configuration and extracts the new pose
  /// - Populates and publishes nav_msgs::msg::Odometry on `odom`
  /// - Broadcasts TF transform from odom_id to body_id using the computed pose
  void joint_state_callback(sensor_msgs::msg::JointState::SharedPtr msg)
  {

    // Update internal odometry state
    turtlelib::WheelCoord phi = {msg->position[0], msg->position[1]}; //Right, Left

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

    // Create pose stamped msg
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = odom_msg.pose.pose.position.x;
    pose.pose.position.y = odom_msg.pose.pose.position.y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = odom_msg.pose.pose.orientation.z;
    pose.pose.orientation.w = 1.0;
    pose.header.stamp = msg->header.stamp;
    poses_.push_back(pose);

    // Publish nav_msgs based on the odometry measurements
    nav_msgs::msg::Path path;
    path.header.stamp = msg->header.stamp;
    path.header.frame_id = odom_id;
    path.poses = poses_;

    this->nav_pub_->publish(path);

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
///
/// \param argc Number of command-line arguments.
/// \param argv Command-line arguments.
/// \return Exit code (0 on normal shutdown).
///
/// Initializes ROS 2, spins the odometry node, then shuts down.
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<odometry>());
  rclcpp::shutdown();
  return 0;
}
