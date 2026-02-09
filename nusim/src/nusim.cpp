/// \file
/// \brief This file creates the simulator node for visualizing the bots in Rviz2.
/// Allows us to add obstacles and arena walls.
///
/// PARAMETERS:
///     Hz_ (double): rate at which the simulator clock ticks
///     x0 (double): Start x position of the red turtlebot3
///     y0 (double): Start y position of the red turtlebot3
///     theta0 (double): Start angle of the red turtlebot3
///     arena_x_length (double): length of the arena
///     arena_y_length (double): width of the arena
///     obstacles_rad (double): radius of each obstacle
///     obstacles_height (double): height of each obstacle
///     obstacles_x (std::vector<double>): Vector of x positions of the obstacles
///     obstacles_y (std::vector<double>): Vector of y positions of the obstacles
/// PUBLISHES:
///     ~/timestep (std_msgs::msg::UInt64): Timestep for the simulation
///     ~/real_walls (visualization_msgs::msg::MarkerArray): Marker array for the arena walls
///     ~/real_obstacles (visualization_msgs::msg::MarkerArray): Marker array for the obstacles
/// SUBSCRIBES:
///     topic_name (topic_type): description of the topic
/// SERVERS:
///     reset_srv (std_srvs::srv::Empty): Resets sim back to initial state
/// CLIENTS:
///     service_name (service_type): description of the service
#include <chrono>
#include <memory>
#include <string>
#include <functional>
#include <vector>
#include <array>
#include "diff_drive.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_srvs/srv/empty.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_ros/buffer.h"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include "sensor_msgs/msg/joint_state.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "nuturtlebot_msgs/msg/wheel_commands.hpp"
#include "nuturtlebot_msgs/msg/sensor_data.hpp"

using turtlelib::DiffDrive;
using turtlelib::Twist2D;
using turtlelib::Wheel_vel;
using turtlelib::WheelCoord;
using turtlelib::Transform2D;
using turtlelib::Vector2D;
using namespace std::chrono_literals;

/// \brief class to create the simulator
class nusimulator : public rclcpp::Node
{
public:
  nusimulator()
  : Node("nusim"), timestep_(0)
  {
        // Specify parameters
    this->declare_parameter<double>("rate", 100.0);
    this->declare_parameter<double>("x0", 0.0);
    this->declare_parameter<double>("y0", 0.0);
    this->declare_parameter<double>("theta0", 0.0);

    this->declare_parameter<double>("arena_x_length", 10.0);
    this->declare_parameter<double>("arena_y_length", 10.0);

    this->declare_parameter<double>("obstacles.r", 0.1);
    this->declare_parameter<double>("obstacles.z", 0.25);
    this->declare_parameter<std::vector<double>>("obstacles.x", std::vector<double>{1.0, 2.0, 3.0});
    this->declare_parameter<std::vector<double>>("obstacles.y",
      std::vector<double>{-1.0, 2.0, -3.0});
    this->declare_parameter<double>("motor_cmd_per_rad_sec", 0.024);
    this->declare_parameter<double>("wheel_radius", 0.033);
    this->declare_parameter<double>("track_width", 0.16);
    this->declare_parameter<double>("encoder_ticks_per_rad", 6.28);

    encoder_ticks_per_rad = this->get_parameter("encoder_ticks_per_rad").as_double();
    motor_cmd_per_rad_sec = this->get_parameter("motor_cmd_per_rad_sec").as_double();
    wheel_rad = this->get_parameter("wheel_radius").as_double();
    track_width = this->get_parameter("track_width").as_double();
    Hz_ = this->get_parameter("rate").as_double();
    x0_ = this->get_parameter("x0").as_double();
    y0_ = this->get_parameter("y0").as_double();
    theta0_ = this->get_parameter("theta0").as_double();

    arena_length = this->get_parameter("arena_x_length").as_double();
    arena_width = this->get_parameter("arena_y_length").as_double();

    obstacle_height = this->get_parameter("obstacles.z").as_double();
    obstacle_rad = this->get_parameter("obstacles.r").as_double();

    obstacle_x = this->get_parameter("obstacles.x").as_double_array();
    obstacle_y = this->get_parameter("obstacles.y").as_double_array();
    // Create dynamic broadcaster - red/base_footprint -> nusim/world


    // Create buffer
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());

        // Create broadcaster
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Create publishers
    // Citation [2]
    rclcpp::QoS qos(10);
    qos.transient_local();
    // End Citation

    // Create Publishers
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("~/real_walls", qos);
    obs_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("~/real_obstacles",
      qos);

    publisher_ = this->create_publisher<std_msgs::msg::UInt64>("~/timestep", 10);

    red_sensor_data_pub = this->create_publisher<nuturtlebot_msgs::msg::SensorData>(
      "red/sensor_data",
      qos
    );

    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);

    // Create Subscribers
    red_wheel_cmd = this->create_subscription<nuturtlebot_msgs::msg::WheelCommands>(
      "red/wheel_cmd",
      10,
      std::bind(&nusimulator::red_wheel_cmd_callback, this, std::placeholders::_1)
    );

    // Citation [2]
    auto period = std::chrono::duration<double>(1.0 / Hz_);
    // End Citation
    RCLCPP_INFO(this->get_logger(), "Time started");

    rate_timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            std::bind(&nusimulator::timer_callback, this));

    broadcast_timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            // Citation [2]
            std::bind(&nusimulator::tf_broadcast, this)
            // End Citation
    );

    reset_srv_ = this->create_service<std_srvs::srv::Empty>(
            "~/reset_timestep",
            // Citation [1]
            std::bind(
                &nusimulator::reset_service_callback, this,
                std::placeholders::_1,
                std::placeholders::_2,
                std::placeholders::_3
            )
            // End Citation
    );
    create_walls();
    create_obstacles();

    // Create Diff Drive Object
    bot = DiffDrive(
    WheelCoord{0.0, 0.0},
    Transform2D{Vector2D{0.0, 0.0}, 0.0},
    wheel_rad,
    track_width);
  }

private:
  // Diff Drive object
  DiffDrive bot{0.0, 0.0};

  /// \brief structure to handle the wall objects
    // Citation [2]
  struct Wall
  {
    double x;
    double y;
    double scalex;
    double scaley;
  };
  // End Citation
  double x0_{0.0};
  double y0_{0.0};
  double theta0_{0.0};
  double Hz_{100.0};
  double motor_cmd_per_rad_sec;
  double encoder_ticks_per_rad;
  double wheel_rad;
  double track_width;

  double arena_length{10.0};
  double arena_width{10.0};
  double wall_height_{0.25};
  double wall_thickness_{0.1};
  double arena_center_x{0.0};
  double arena_center_y{0.0};

  double obstacle_rad{0.1};
  double obstacle_height{0.25};

  // Variables
  std::vector<double> obstacle_x;
  std::vector<double> obstacle_y;
  Wheel_vel vel_{0.0, 0.0}; // Initially at rest
  WheelCoord pos_{0.0, 0.0}; // Initially at zero
  WheelCoord total_pos_{0.0, 0.0};
  Transform2D config_{{0.0, 0.0}, 0.0};

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obs_pub_;
  rclcpp::Publisher<nuturtlebot_msgs::msg::SensorData>::SharedPtr red_sensor_data_pub;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Subscription<nuturtlebot_msgs::msg::WheelCommands>::SharedPtr red_wheel_cmd;

  /// \brief Called every timer tick, right now just publishes a simple message
    // End Citation
  void timer_callback()
  {
    auto current_time = this->get_clock()->now();
    std_msgs::msg::UInt64 msg;
    msg.data = timestep_++;
    publisher_->publish(msg);
    /// \todo Update wheel positions with vel_
    pos_.right = vel_.right_vel * (1.0 / Hz_);
    pos_.left = vel_.left_vel * (1.0 / Hz_);
    total_pos_.right += pos_.right;
    total_pos_.left += pos_.left;

    /// \todo Publish them on red/sensor_data as a SensorData msg
    // Convert to SensorData
    nuturtlebot_msgs::msg::SensorData data;
    data.stamp = current_time;
    data.left_encoder = total_pos_.left * encoder_ticks_per_rad;
    data.right_encoder = total_pos_.right * encoder_ticks_per_rad;

    red_sensor_data_pub->publish(data);
    /// \todo Use forward kinematics from DiffDrive update the position of the red robot and publish the appropriate frame
    bot.update_config(total_pos_);

    // Grab new bot config and update member variables for tf broadcast
    config_ = bot.track_bot_config();
    x0_ = config_.translation().x;
    y0_ = config_.translation().y;
    theta0_ = config_.rotation();

    //Publish joint states
    auto joint = sensor_msgs::msg::JointState();
    joint.header.stamp = current_time;
    // Names
    joint.name.push_back("wheel_right_joint");
    joint.name.push_back("wheel_left_joint");

    joint.position = {total_pos_.right, total_pos_.left};
    joint.velocity = {vel_.right_vel, vel_.left_vel};

    this->joint_state_pub_->publish(joint);

  }
  /// \brief Service callback to reset the simulator to its initial state
  /// \param request_header
  /// \param request
  /// \param response
  void reset_service_callback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Empty::Request> request,
    const std::shared_ptr<std_srvs::srv::Empty::Response> response
  )
  {
    (void) request_header;
    (void) request;
    (void) response;
    timestep_ = 0;
    RCLCPP_INFO(this->get_logger(), "Timestep reset to 0");
  }
  /// \brief Called on a timer, continually broadcasts the transform from nusim/world to red/base_footprint
  void tf_broadcast()
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->get_clock()->now();
    t.header.frame_id = "nusim/world";
    t.child_frame_id = "red/base_footprint";

    t.transform.translation.x = x0_;
    t.transform.translation.y = y0_;

    tf2::Quaternion q;
    q.setRPY(0, 0, theta0_);
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    tf_broadcaster_->sendTransform(t);
  }
  /// \brief Create four walls objects
  /// \param wall_depth
  /// \param arena_length
  std::vector<Wall> make_walls(double wall_depth, double arena_length)
  {
    return {
      {0.0, wall_depth / 2.0 - arena_length / 2.0, arena_length, wall_depth},
      {0.0, -wall_depth / 2.0 + arena_length / 2.0, arena_length, wall_depth},
      {wall_depth / 2.0 - arena_length / 2.0, 0.0, wall_depth, arena_length},
      {arena_length / 2.0 - wall_depth / 2.0, 0.0, wall_depth, arena_length}
    };
  }
  /// \brief Create the four walls of the arena
  void create_walls()
  {
    visualization_msgs::msg::MarkerArray marker_arr;
        // Begin Citation [2]
    auto walls = make_walls(wall_thickness_, arena_length);
    for (std::size_t i = 0; i < walls.size(); ++i) {
        // End Citation
      const auto & w = walls[i];
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "nusim/world";
      marker.header.stamp = this->now();

      marker.ns = "basic_shapes";
            // Begin Citation [2]
      marker.id = static_cast<int>(i);
            // End Citation

      marker.type = visualization_msgs::msg::Marker::CUBE;

      marker.action = visualization_msgs::msg::Marker::ADD;

      marker.pose.position.x = w.x;
      marker.pose.position.y = w.y;
      marker.pose.position.z = wall_height_ / 2;
      marker.pose.orientation.x = 0.0;
      marker.pose.orientation.y = 0.0;
      marker.pose.orientation.z = 0.0;
      marker.pose.orientation.w = 1.0;

      marker.scale.x = w.scalex;
      marker.scale.y = w.scaley;
      marker.scale.z = wall_height_;

      marker.color.r = 1.0f;
      marker.color.g = 0.0f;
      marker.color.b = 0.0f;
      marker.color.a = 1.0;         // Don't forget to set the alpha!
      marker_arr.markers.push_back(marker);
    }
    marker_pub_->publish(marker_arr);
  }
  /// \brief Create cylindrical obstacles based on yaml parameters
  void create_obstacles()
  {
        // Citation [2]
    visualization_msgs::msg::MarkerArray obs_arr;
    for (size_t i = 0; i < obstacle_x.size(); ++i) {
      if (obstacle_x.size() != obstacle_y.size()) {
        throw std::runtime_error("obstacles x and y lists must be the same size");
      }
      // End Citation
      double x = obstacle_x[i];
      double y = obstacle_y[i];
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "nusim/world";
      marker.header.stamp = this->now();
      marker.ns = "basic_shapes";
      marker.id = static_cast<int>(i);
      marker.type = visualization_msgs::msg::Marker::CYLINDER;

      marker.action = visualization_msgs::msg::Marker::ADD;

      marker.pose.position.x = x;
      marker.pose.position.y = y;
      marker.pose.position.z = obstacle_height / 2;
      marker.pose.orientation.x = 0.0;
      marker.pose.orientation.y = 0.0;
      marker.pose.orientation.z = 0.0;
      marker.pose.orientation.w = 1.0;

      marker.scale.x = obstacle_rad;
      marker.scale.y = obstacle_rad;
      marker.scale.z = obstacle_height;

      marker.color.r = 1.0f;
      marker.color.g = 0.0f;
      marker.color.b = 0.0f;
      marker.color.a = 1.0;
      obs_arr.markers.push_back(marker);
    }
    obs_pub_->publish(obs_arr);
  }

  void red_wheel_cmd_callback(const nuturtlebot_msgs::msg::WheelCommands::SharedPtr msg)
  {
    // Sets the wheel velocities of the robot
    // Clamp values to [-265, 265]
    int right_vel_mcu = std::clamp(msg->right_velocity, -265, 265);
    int left_vel_mcu = std::clamp(msg->left_velocity, -265, 265);

    vel_.right_vel = right_vel_mcu * motor_cmd_per_rad_sec;  // Now rad/sec for velocity
    vel_.left_vel = left_vel_mcu * motor_cmd_per_rad_sec;
  };

  rclcpp::TimerBase::SharedPtr rate_timer_;
  rclcpp::TimerBase::SharedPtr broadcast_timer_;

    // tf stuff
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr publisher_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_srv_;
  uint64_t timestep_;
};
/// \brief main functions for spinning the node
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nusimulator>());
  rclcpp::shutdown();
  return 0;
}
