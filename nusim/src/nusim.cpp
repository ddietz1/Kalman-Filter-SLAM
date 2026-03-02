/// \file
/// \brief ROS 2 simulator node for the NU turtlebot simulation environment.
///
/// This node publishes RViz2 visualization markers for the arena walls and obstacles, maintains a
/// simulation timestep counter, simulates wheel encoder and joint state feedback for a single
/// (red) differential-drive robot, and continuously broadcasts the robot pose transform for TF.
///
/// The simulator:
/// - Uses a fixed-rate timer as the simulation "clock"
/// - Converts commanded wheel velocities (motor command units) into wheel angular velocities (rad/s)
/// - Integrates wheel motion to produce encoder ticks and joint states
/// - Updates robot pose using turtlelib::DiffDrive forward kinematics
/// - Publishes visualization markers for static arena features (walls/obstacles)
/// - Broadcasts TF from nusim/world to red/base_footprint
///
/// PARAMETERS:
///   - rate (double): Simulation update rate in Hz. Used for timer period and integration step (dt = 1/rate).
///   - x0 (double): Initial x position (m) of the red robot in nusim/world.
///   - y0 (double): Initial y position (m) of the red robot in nusim/world.
///   - theta0 (double): Initial yaw angle (rad) of the red robot in nusim/world.
///   - arena_x_length (double): Arena length in x (m). Used to size and place wall markers.
///   - arena_y_length (double): Arena width in y (m). (Declared and stored; walls currently use arena_x_length in make_walls()).
///   - obstacles.r (double): Obstacle radius (m) used for visualization marker scale.
///   - obstacles.z (double): Obstacle height (m) used for visualization marker scale.
///   - obstacles.x (std::vector<double>): X positions (m) for each cylindrical obstacle.
///   - obstacles.y (std::vector<double>): Y positions (m) for each cylindrical obstacle.
///   - motor_cmd_per_rad_sec (double): Conversion factor from motor command units (mcu) to rad/s.
///     Each command value is multiplied by this factor to obtain wheel angular velocity.
///   - wheel_radius (double): Wheel radius (m) used by turtlelib::DiffDrive.
///   - track_width (double): Track width (m) used by turtlelib::DiffDrive.
///   - encoder_ticks_per_rad (double): Conversion factor from wheel radians to encoder ticks.
///     Encoder ticks are computed as (wheel_angle_rad * encoder_ticks_per_rad).
///
/// PUBLISHES:
///   - ~/timestep (std_msgs::msg::UInt64): Monotonically increasing simulation timestep counter.
///   - ~/real_walls (visualization_msgs::msg::MarkerArray): Static wall markers for RViz2 (transient_local).
///   - ~/real_obstacles (visualization_msgs::msg::MarkerArray): Static obstacle markers for RViz2 (transient_local).
///   - red/sensor_data (nuturtlebot_msgs::msg::SensorData): Simulated encoder tick readings (and stamp) for the red robot.
///   - joint_states (sensor_msgs::msg::JointState): Simulated wheel joint positions and velocities.
///
/// SUBSCRIBES:
///   - red/wheel_cmd (nuturtlebot_msgs::msg::WheelCommands): Commanded wheel velocities in motor command units (mcu).
///
/// SERVERS:
///   - ~/reset_timestep (std_srvs::srv::Empty): Resets the simulation timestep counter to 0.
///     (Note: this service resets only the timestep counter in the current implementation.)
///
#include <chrono>
#include <memory>
#include <string>
#include <functional>
#include <vector>
#include <array>
#include <random>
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
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "nuturtlebot_msgs/msg/wheel_commands.hpp"
#include "nuturtlebot_msgs/msg/sensor_data.hpp"
#include "nav_msgs/msg/path.hpp"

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
  /// \brief Construct the simulator node, declare/read parameters, and create ROS interfaces.
  ///
  /// This constructor:
  /// - Declares and reads simulation, arena, obstacle, and robot parameters
  /// - Creates publishers/subscribers, timers, TF broadcaster, and reset service
  /// - Publishes static wall and obstacle marker arrays
  /// - Initializes the turtlelib::DiffDrive model for the red robot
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
    this->declare_parameter<std::vector<double>>("obstacles.x", std::vector<double>{0.5, 2.0, 3.0});
    this->declare_parameter<std::vector<double>>("obstacles.y",
      std::vector<double>{-0.5, 2.0, -3.0});
    this->declare_parameter<double>("motor_cmd_per_rad_sec", 0.024);
    this->declare_parameter<double>("wheel_radius", 0.033);
    this->declare_parameter<double>("track_width", 0.16);
    this->declare_parameter<double>("encoder_ticks_per_rad", 6.28);

    this->declare_parameter<double>("input_noise", 0.0);
    this->declare_parameter<double>("slip_fraction", 0.0);
    this->declare_parameter<double>("basic_sensor_variance", 0.0);
    this->declare_parameter<double>("collision_radius", 0.5);
    this->declare_parameter<double>("base_footprint_offset", -0.064);

    // LIDAR declare parameters
    this->declare_parameter<double>("max_range", 3.5); // 3500 mms
    this->declare_parameter<double>("min_range", 0.12); //120 mms
    this->declare_parameter<int>("angle_increment", 1); // 1 degree
    this->declare_parameter<int>("sampling_rate", 1800); // 1.8 kHz
    this->declare_parameter<double>("resolution", 1.0);
    this->declare_parameter<double>("noise_level", 0.0);

    this->declare_parameter<bool>("draw_only", false); // Only draw landmarks
    
    
    encoder_ticks_per_rad = this->get_parameter("encoder_ticks_per_rad").as_double();
    motor_cmd_per_rad_sec = this->get_parameter("motor_cmd_per_rad_sec").as_double();
    wheel_rad = this->get_parameter("wheel_radius").as_double();
    track_width = this->get_parameter("track_width").as_double();
    Hz_ = this->get_parameter("rate").as_double();
    x0_ = this->get_parameter("x0").as_double();
    y0_ = this->get_parameter("y0").as_double();
    theta0_ = this->get_parameter("theta0").as_double();
    base_footprint_offset_ = this->get_parameter("base_footprint_offset").as_double();
    slip_fraction = this->get_parameter("slip_fraction").as_double();

    // Arena and obstacle parameters
    arena_length = this->get_parameter("arena_x_length").as_double();
    arena_width = this->get_parameter("arena_y_length").as_double();

    obstacle_height = this->get_parameter("obstacles.z").as_double();
    obstacle_rad = this->get_parameter("obstacles.r").as_double();

    obstacle_x = this->get_parameter("obstacles.x").as_double_array();
    obstacle_y = this->get_parameter("obstacles.y").as_double_array();
    collision_rad_ = this->get_parameter("collision_radius").as_double();

    // LIDAR get parameters
    max_lidar_range_ = this->get_parameter("max_range").as_double();
    min_lidar_range_ = this->get_parameter("min_range").as_double();
    angle_increment_ = this->get_parameter("angle_increment").as_int();
    sampling_rate_ = this->get_parameter("sampling_rate").as_int();
    resolution_ = this->get_parameter("resolution").as_double();
    noise_level_ = this->get_parameter("noise_level").as_double();

    for (size_t i = 0; i < obstacle_x.size(); ++i)
    {
        RCLCPP_INFO(this->get_logger(), "obstacle_x[%zu] = %f", i, obstacle_x[i]);
    }

    // Distributions
    slip_dist = std::uniform_real_distribution<double>{-slip_fraction, slip_fraction};
    noise_dist = std::normal_distribution<double>{0.0, noise_level_};
    // Create buffer
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());

        // Create broadcaster
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // Citation [2]
    rclcpp::QoS qos(10);
    qos.transient_local();
    // End Citation

    // Create Publishers
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("~/real_walls", qos);

    fake_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/fake_sensor", qos);

    obs_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("~/real_obstacles",
      qos);

    publisher_ = this->create_publisher<std_msgs::msg::UInt64>("~/timestep", 10);

    red_sensor_data_pub = this->create_publisher<nuturtlebot_msgs::msg::SensorData>(
      "red/sensor_data",
      qos
    );

    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);

    nav_pub_ = this->create_publisher<nav_msgs::msg::Path>("nav_msgs", 10);

    laser_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("laser_scan", 10);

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

    // Create Timers
    rate_timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            std::bind(&nusimulator::timer_callback, this));

    broadcast_timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            // Citation [2]
            std::bind(&nusimulator::tf_broadcast, this)
            // End Citation
    );

    fake_marker_timer_ = this->create_wall_timer(
      200ms,
      std::bind(&nusimulator::fake_marker_callback, this)
    );

    laser_timer_ = this->create_wall_timer(
      200ms,
      std::bind(&nusimulator::laserScan_callback, this)
    );

    // Create Services
    reset_srv_ = this->create_service<std_srvs::srv::Empty>(
            "~/reset_timestep",
            // Citation [1]
            std::bind(
                &nusimulator::reset_service_callback, this,
                std::placeholders::_1,
                std::placeholders::_2
            )
            // End Citation
    );
    create_walls();
    create_obstacles();
    create_fake_obstacles();

    // Create Diff Drive Object
    bot = DiffDrive(
    WheelCoord{0.0, 0.0},
    Transform2D{Vector2D{0.0, 0.0}, 0.0},
    wheel_rad,
    track_width);
  }

private:
  // Pointers
  rclcpp::TimerBase::SharedPtr rate_timer_;
  rclcpp::TimerBase::SharedPtr broadcast_timer_;
  rclcpp::TimerBase::SharedPtr fake_marker_timer_;
  rclcpp::TimerBase::SharedPtr laser_timer_;

  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_srv_;

  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obs_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr fake_marker_pub_;
  rclcpp::Publisher<nuturtlebot_msgs::msg::SensorData>::SharedPtr red_sensor_data_pub;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr nav_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr laser_pub_;

  rclcpp::Subscription<nuturtlebot_msgs::msg::WheelCommands>::SharedPtr red_wheel_cmd;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // RNG
  std::mt19937 & get_random()
 {
     // static variables inside a function are created once and persist for the remainder of the program
     static std::random_device rd{}; 
     static std::mt19937 mt{rd()};
     // we return a reference to the pseudo-random number genrator object. This is always the
     // same object every time get_random is called
     return mt;
 }

  uint64_t timestep_;
  // Diff Drive object
  DiffDrive bot{0.0, 0.0};

  // Create PoseStamped array to hold poses for Path
  std::vector<geometry_msgs::msg::PoseStamped> poses_;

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
  double collision_rad;
  bool collided = false;

  double arena_length{10.0};
  double arena_width{10.0};
  double wall_height_{0.25};
  double wall_thickness_{0.1};
  double arena_center_x{0.0};
  double arena_center_y{0.0};

  double obstacle_rad{0.1};
  double obstacle_height{0.25};
  double collision_rad_{};
  double base_footprint_offset_{};

  // LIDAR vars
  double max_lidar_range_{};
  double min_lidar_range_{};
  int angle_increment_{};
  int sampling_rate_{};
  double resolution_{};
  double noise_level_{};

  // Variables
  std::vector<double> obstacle_x;
  std::vector<double> obstacle_y;
  Wheel_vel vel_{0.0, 0.0}; // Initially at rest
  WheelCoord pos_{0.0, 0.0}; // Initially at zero
  WheelCoord total_pos_{0.0, 0.0};
  WheelCoord encoder_pos_{0.0, 0.0};
  Transform2D config_{{0.0, 0.0}, 0.0};
  double omg_i{}; // Gaussian noise
  double eta_l{}; // slip fraction for left wheel
  double eta_r{}; // slip fraction for right wheel
  double slip_fraction{0.0};
  // Generate uniform random for slip_fraction and sensor variance
  std::uniform_real_distribution<double> slip_dist{0.0, 0.0};
  std::normal_distribution<double> noise_dist{};

  // RCLCPP_INFO(this->get_logger(), "Slip fraction is %f", slip_fraction);
  // std::uniform_real_distribution<double> slip_dist{};
  double omg_sensor{0.0};
  visualization_msgs::msg::MarkerArray fake_mark_arr;

  // Collision vars
  bool has_collided_ = false;
  double collided_x{};  // Stores the last position before a collision
  double collided_y{};

  /// \brief Called at 5 Hz to publish LaserScan messages of simulated lidar data
  void laserScan_callback()
  {
    // header
    auto current_time = this->get_clock()->now();
    // initialize LaserScan
    sensor_msgs::msg::LaserScan scanData;
    std::vector<float> ranges;
    /// \todo For loop through 360 / angle_increment
    double total_vector = max_lidar_range_ - min_lidar_range_;
    double distance = 0.0;
    for (int i = 0; i < 360 / angle_increment_; i++)
    {
      auto hit = false;
      auto angle = theta0_ + (static_cast<double>(i) * angle_increment_ * M_PI / 180.0); // angle in the robot frame
      auto laser_vec_x = total_vector * std::cos(angle);
      auto laser_vec_y = total_vector * std::sin(angle);
      /// \todo step through the vector
      auto dx = laser_vec_x / total_vector;
      auto dy = laser_vec_y / total_vector;
      for (double k = 0.0; k < total_vector; k += (total_vector / 101))
      {
        auto x = x0_ + (dx * k);
        auto y = y0_ + (dy * k);

        // Loop through obstacles
        for (size_t j = 0; j < obstacle_x.size(); ++j)
        {
          // Recall the obstacles are in world frame
          auto obs_x = obstacle_x[j];
          auto obs_y = obstacle_y[j];
          if (((x - obs_x)*(x - obs_x) + (y - obs_y)*(y - obs_y)) <= (obstacle_rad*obstacle_rad))
          {
            hit = true;
            break; // Dont keep moving through the obstacles
          }
          // Check if a wall was hit, basically if it went outside the arena bounds
          if ((abs(x) > ((arena_length / 2) - wall_thickness_)) || (abs(y) > ((arena_width / 2) - wall_thickness_)))
          {
            hit = true;
            break;
          }
        }
        if (hit) {
          distance = sqrt(((x - x0_)*(x - x0_)) + ((y - y0_)*(y - y0_)));
          distance += noise_dist(get_random()); // Add some LIDAR noise
          break;
        }
        else
        {
          distance = 0.0;
        }
      }
      ranges.push_back(distance);
    }
    scanData.header.stamp = current_time;
    scanData.header.frame_id = "red/base_footprint";
    scanData.angle_min = 0.0;
    scanData.angle_max = 2.0 * M_PI;
    scanData.angle_increment = (2 * M_PI) / (360.0 / angle_increment_);
    scanData.time_increment = (1.0f / sampling_rate_);
    scanData.scan_time = 0.2f;
    scanData.range_min = min_lidar_range_;
    scanData.range_max = max_lidar_range_;
    scanData.ranges = ranges;
    laser_pub_->publish(scanData);
  }

  /// \brief Called at 5 Hz to publish a MarkerArray of cylindrical obstacles based on where the robot thinks they are
  void fake_marker_callback()
  {
    fake_mark_arr.markers.clear();
    // auto current_time = this->get_clock()->now();

    // Input noise
    std::normal_distribution<> sensor_dist(0.0, this->get_parameter("basic_sensor_variance").as_double());
    omg_sensor = sensor_dist(get_random());

    for (size_t i = 0; i < obstacle_x.size(); ++i)
    {
      double x = obstacle_x[i] - x0_;
      double y = obstacle_y[i] - y0_;

      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "red/base_footprint";  /// \todo change to red base_footprint
      marker.ns = "fake_sensor_data";
      marker.id = static_cast<int>(i);
      marker.header.stamp = rclcpp::Time(0);

      marker.type = visualization_msgs::msg::Marker::CYLINDER;
      if (sqrt((x*x) + (y*y)) > max_lidar_range_)
      {
        marker.action = visualization_msgs::msg::Marker::DELETE;
      }

      /// \todo Need transform into the robot frame
      // Transform to Robot frame
      const double cos = std::cos(theta0_);
      const double sin = std::sin(theta0_);
      /// \todo BEGIN CITATION AMBER HANDAL
      double x_robot = cos * x + sin * y;
      double y_robot = -sin * x + cos * y;
      // END CITATION

      marker.pose.position.x = x_robot + omg_sensor;
      marker.pose.position.y = y_robot + omg_sensor;
      marker.pose.position.z = obstacle_height / 2;
      marker.pose.orientation.x = 0.0;
      marker.pose.orientation.y = 0.0;
      marker.pose.orientation.z = 0.0;
      marker.pose.orientation.w = 1.0;

      marker.scale.x = obstacle_rad + omg_sensor;
      marker.scale.y = obstacle_rad + omg_sensor;
      marker.scale.z = obstacle_height + omg_sensor;

      marker.color.r = 1.0f;
      marker.color.g = 1.0f;
      marker.color.b = 0.0f;
      marker.color.a = 1.0;
      fake_mark_arr.markers.push_back(marker);
    }
    fake_marker_pub_->publish(fake_mark_arr);
  }
  /// \brief Called at the simulation rate to advance the simulation state and publish outputs.
  ///
  /// This callback:
  /// - Increments and publishes the ~/timestep counter
  /// - Integrates wheel angles from current wheel angular velocities (vel_) using dt = 1/Hz_
  /// - Updates accumulated wheel positions and publishes encoder ticks on red/sensor_data
  /// - Updates robot pose using DiffDrive forward kinematics and stores pose for TF broadcasting
  /// - Publishes wheel joint positions/velocities on joint_states
  void timer_callback()
  {
    auto current_time = this->get_clock()->now();
    std_msgs::msg::UInt64 msg;
    msg.data = timestep_++;
    publisher_->publish(msg);

    // Generate random num between -slip_fraction and slip_fraction
    eta_l = slip_dist(get_random());
    eta_r = slip_dist(get_random());
    // RCLCPP_INFO(this->get_logger(), "error r is:%f", eta_r);

    // Compute position for pure encoder reading
    encoder_pos_.right += vel_.right_vel * (1.0 / Hz_);
    encoder_pos_.left += vel_.left_vel * (1.0 / Hz_);
    // Compute actual position with slip
    pos_.right = (vel_.right_vel * (1.0 / Hz_)) * (1 + eta_r);
    pos_.left = (vel_.left_vel * (1.0 / Hz_)) * (1 + eta_l);
    total_pos_.right += pos_.right;
    total_pos_.left += pos_.left;

    // Convert to SensorData
    nuturtlebot_msgs::msg::SensorData data;
    data.stamp = current_time;
    data.left_encoder = encoder_pos_.left * encoder_ticks_per_rad;
    data.right_encoder = encoder_pos_.right * encoder_ticks_per_rad;

    bot.update_config(total_pos_);

    // Grab new bot config and update member variables for tf broadcast
    config_ = bot.track_bot_config();
    x0_ = config_.translation().x;
    y0_ = config_.translation().y;
    theta0_ = config_.rotation();

    // Collision detection, loop through obstacle_x and y vectors to check collision
    for (size_t i = 0; i < obstacle_x.size(); ++i)
    {
      double x = obstacle_x[i];
      double y = obstacle_y[i];
      // Dist between obstacle and object center
      double intersect = sqrt((x - x0_)*(x - x0_) + (y - y0_)*(y - y0_));
      // RCLCPP_INFO(this->get_logger(), "Intersection radius is %f", intersect);
      /// \todo Will need to add object radius here
      auto dist = (obstacle_rad + (collision_rad + base_footprint_offset_));
      if (intersect < dist)
      {
        // Compute the line between the robot center and the obstacle center, intersect
        // Move the robot's center along this line so that the collision circles are tangent
        // Update x0_ and y0_
        auto dx = x - x0_;
        auto dy = y - y0_;
        auto nx = dx / intersect;
        auto ny = dy / intersect;
        x0_ = x - nx * dist;
        y0_ = y - ny * dist;
        Transform2D t = {{x0_, y0_}, theta0_};
        bot.force_config(t);
        collided = true;
        /// \todo Not sure what to do here to publish wheel joint states without moving the bot
        break;
      }
    }
    red_sensor_data_pub->publish(data);

    // Update the path with the new robot pose
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = x0_;
    pose.pose.position.y = y0_;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = theta0_;
    pose.pose.orientation.w = 1.0;
    pose.header.stamp = current_time;
    poses_.push_back(pose);

    // Create nav_msgs Path object
    nav_msgs::msg::Path path;
    path.header.stamp = current_time;
    path.header.frame_id = "nusim/world";
    path.poses = poses_;

    // Publish nav msg
    this->nav_pub_->publish(path);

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
  /// \brief Service callback to reset the simulator timestep counter.
  ///
  /// \param request_header ROS middleware request header (unused).
  /// \param request Empty service request (unused).
  /// \param response Empty service response (unused).
  ///
  /// Resets timestep_ to 0 and logs an informational message.
  void reset_service_callback(
    const std::shared_ptr<std_srvs::srv::Empty::Request>,
    std::shared_ptr<std_srvs::srv::Empty::Response>
  )
  {
    timestep_ = 0;
    RCLCPP_INFO(this->get_logger(), "Timestep reset to 0");
  }
  /// \brief Broadcast the transform from nusim/world to red/base_footprint.
  ///
  /// Uses the current stored pose (x0_, y0_, theta0_) to populate a TransformStamped and
  /// sends it via the tf2_ros::TransformBroadcaster.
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
      marker.color.a = 1.0;
      marker_arr.markers.push_back(marker);
    }
    marker_pub_->publish(marker_arr);
  }
  /// \brief Create cylindrical obstacles based on yaml parameters
  void create_obstacles()
  {
    // Citation [2]
    if (obstacle_x.size() != obstacle_y.size()) {
      throw std::runtime_error("obstacles x and y lists must be the same size");
    }
    visualization_msgs::msg::MarkerArray obs_arr;
    for (size_t i = 0; i < obstacle_x.size(); ++i) {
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

  void create_fake_obstacles()
  {
    for (size_t i = 0; i < obstacle_x.size(); ++i)
    {
      double x = obstacle_x[i];
      double y = obstacle_y[i];

      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "red/base_footprint";
      marker.header.stamp = rclcpp::Time(0);
      marker.ns = "fake_sensor_data";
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
      marker.color.g = 1.0f;
      marker.color.b = 0.0f;
      marker.color.a = 1.0;
      fake_mark_arr.markers.push_back(marker);
    }
    fake_marker_pub_->publish(fake_mark_arr);

  }

  /// \brief Subscriber callback for commanded wheel velocities for the red robot.
  ///
  /// \param msg Incoming WheelCommands message containing left/right motor command units (mcu).
  ///
  /// Clamps each command to [-265, 265] then converts to wheel angular velocity (rad/s) using
  /// motor_cmd_per_rad_sec, storing the result in vel_.
  void red_wheel_cmd_callback(const nuturtlebot_msgs::msg::WheelCommands::SharedPtr msg)
  {
    // Sets the wheel velocities of the robot
    // Clamp values to [-265, 265]
    int right_vel_mcu = std::clamp(msg->right_velocity, -265, 265);
    int left_vel_mcu = std::clamp(msg->left_velocity, -265, 265);

    // Input noise
    std::normal_distribution<> d(0.0, this->get_parameter("input_noise").as_double());
    if ((right_vel_mcu == 0) && (left_vel_mcu == 0))
    {
      omg_i = 0.0;
    }
    else {
      omg_i = d(get_random());
    }

    vel_.right_vel = (right_vel_mcu * motor_cmd_per_rad_sec) + omg_i;  // Now rad/sec for velocity
    vel_.left_vel = (left_vel_mcu * motor_cmd_per_rad_sec) + omg_i;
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
  rclcpp::spin(std::make_shared<nusimulator>());
  rclcpp::shutdown();
  return 0;
}
