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
#include "std_srvs/srv/empty.hpp"
#include "nuturtle_control_interfaces/srv/control.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

class circle : public rclcpp::Node
{
public:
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
  int direction_ = 1;
  int frequency;
  int timer_count_;

  void timer_callback()
  {
    // Initialize empty Twist msg
    geometry_msgs::msg::Twist vel;
    vel.angular.z = velocity_ * direction_;
    // Vb = omega * radius
    vel.linear.x = (velocity_ * radius_) * direction_;
    vel.linear.y = 0.0;

    this->vel_pub->publish(vel);
  }

  void control_callback(
    const std::shared_ptr<nuturtle_control_interfaces::srv::Control::Request> request,
    const std::shared_ptr<nuturtle_control_interfaces::srv::Control::Response> response
  )
  {
    velocity_ = request->velocity;
    radius_ = request->radius;
  }

  void reverse_callback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> request,
    const std::shared_ptr<std_srvs::srv::Empty::Response> response
  )
  {
    direction_ *= -1;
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
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<circle>());
  rclcpp::shutdown();
  return 0;
}