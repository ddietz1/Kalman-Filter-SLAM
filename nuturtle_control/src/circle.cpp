/// \file
/// \brief ROS 2 node that publishes velocity commands to drive the robot in a circle.
///
/// This node continuously publishes geometry_msgs::msg::Twist commands on `cmd_vel` at a fixed rate.
/// The angular velocity and circle radius are set via a custom `control` service. Two additional
/// services allow reversing the direction of motion and stopping the robot.
///
/// PARAMETERS:
///   - frequency (int): Command publish frequency in Hz. Used to set the wall-timer period
///     (period = 1000/frequency ms).
///
/// PUBLISHES:
///   - cmd_vel (geometry_msgs::msg::Twist): Velocity command for the robot.
///     - angular.z is set to the commanded angular velocity (rad/s)
///     - linear.x is set to angular.z * radius (m/s)
///
/// SERVICES:
///   - control (nuturtle_control_interfaces::srv::Control): Sets the commanded angular velocity and radius.
///     - Request fields used:
///       - velocity (double): Desired angular velocity about z (rad/s).
///       - radius (double): Desired circle radius (m). Used to compute linear.x = velocity * radius.
///   - reverse (std_srvs::srv::Empty): Reverses the direction of motion by negating the current velocity.
///   - stop (std_srvs::srv::Empty): Stops the robot by setting velocity to 0.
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
#include "std_srvs/srv/empty.hpp"
#include "nuturtle_control_interfaces/srv/control.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

class circle : public rclcpp::Node
{
public:
  /// \brief Construct the circle command node and create ROS interfaces.
  ///
  /// This constructor:
  /// - Declares and reads the `frequency` parameter
  /// - Creates a publisher for cmd_vel
  /// - Creates a periodic timer to publish Twist commands
  /// - Creates three services:
  ///   - control: set velocity and radius
  ///   - reverse: negate current velocity
  ///   - stop: zero current velocity
  circle()
  : Node("circle"), timer_count_(0)
  {
  // Specifiy Parameters
  this->declare_parameter<int>("frequency", 100.0); // Hz
  
  // Get Parameters
  frequency = this->get_parameter("frequency").as_int();

  // Create publishers
  vel_pub = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

  // Create Timers
  // CITATION [5]
  auto period = std::chrono::milliseconds(1000 / frequency);
  // END CITATION
  timer = create_wall_timer(
    period,
    std::bind(&circle::timer_callback, this)
  );
  // Create Services
  control_srv = this->create_service<nuturtle_control_interfaces::srv::Control>(
    "control",
    std::bind(
        &circle::control_callback, this,
        std::placeholders::_1,
        std::placeholders::_2
    )
  );

  reverse_srv = this->create_service<std_srvs::srv::Empty>(
    "reverse",
    std::bind(
        &circle::reverse_callback, this,
        std::placeholders::_1,
        std::placeholders::_2
    )
  );
  
  stop_srv = this->create_service<std_srvs::srv::Empty>(
    "stop",
    std::bind(
        &circle::stop_callback, this,
        std::placeholders::_1,
        std::placeholders::_2
    )
  );
  }
private:
  rclcpp::TimerBase::SharedPtr timer;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub;

  rclcpp::Service<nuturtle_control_interfaces::srv::Control>::SharedPtr control_srv;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reverse_srv;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr stop_srv;

  // Initialize params that will be set with services
  double velocity_ = 0.0;
  double radius_ = 0.0;
  int frequency;
  int timer_count_;

  /// \brief Timer callback that publishes the current Twist command on cmd_vel.
  ///
  /// Populates a geometry_msgs::msg::Twist message as:
  /// - angular.z = velocity_ (rad/s)
  /// - linear.x  = velocity_ * radius_ (m/s)
  /// - linear.y  = 0.0
  ///
  /// and publishes it on `cmd_vel`.
  void timer_callback()
  {
    // Initialize empty Twist msg
    geometry_msgs::msg::Twist vel;
    vel.angular.z = velocity_;
    // Vb = omega * radius
    vel.linear.x = (velocity_ * radius_);
    vel.linear.y = 0.0;

    this->vel_pub->publish(vel);
  }

  /// \brief Service callback to set the commanded angular velocity and circle radius.
  ///
  /// \param request Incoming service request containing desired velocity and radius.
  /// \param response Outgoing service response (unused by this implementation).
  ///
  /// Updates:
  /// - velocity_ = request->velocity
  /// - radius_   = request->radius
  void control_callback(
    const std::shared_ptr<nuturtle_control_interfaces::srv::Control::Request> request,
    const std::shared_ptr<nuturtle_control_interfaces::srv::Control::Response> response
  )
  {
    velocity_ = request->velocity;
    radius_ = request->radius;
  }

  /// \brief Service callback to reverse direction of motion.
  ///
  /// \param request Empty service request (unused).
  /// \param response Empty service response (unused).
  ///
  /// Negates the current commanded angular velocity:
  /// - velocity_ *= -1

  /// \brief Service callback to stop the robot motion.
  ///
  /// \param request Empty service request (unused).
  /// \param response Empty service response (unused).
  ///
  /// Sets:
  /// - velocity_ = 0.0
  void reverse_callback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> request,
    const std::shared_ptr<std_srvs::srv::Empty::Response> response
  )
  {
    velocity_ *= -1;
  }

  void stop_callback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> request,
    const std::shared_ptr<std_srvs::srv::Empty::Response> response
  )
  {
    velocity_ = 0.0;
  }
};

/// \brief main functions for spinning the node
///
/// \param argc Number of command-line arguments.
/// \param argv Command-line arguments.
/// \return Exit code (0 on normal shutdown).
///
/// Initializes ROS 2, spins the circle node, then shuts down.
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<circle>());
  rclcpp::shutdown();
  return 0;
}