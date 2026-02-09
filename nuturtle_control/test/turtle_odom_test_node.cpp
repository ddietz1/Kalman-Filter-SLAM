/// \file
/// \brief Catch2 integration test that verifies an odometry TF transform is being broadcast.
///
/// This test creates a ROS 2 node that publishes wheel joint states on `joint_states` and sets up a
/// TF2 listener. It repeatedly spins the node while publishing a JointState message, attempting to
/// look up the transform from the odometry frame to the robot base frame.
///
/// The test passes if a transform from `odom` to `base_footprint` is successfully received within
/// the timeout window and matches the expected identity transform values.
///
/// PUBLISHES:
///   - joint_states (sensor_msgs::msg::JointState): Wheel joint states used to drive downstream odometry updates.
///
/// SUBSCRIBES:
///   - TF2 transforms via tf2_ros::TransformListener (listens to /tf and /tf_static internally).
///
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <rclcpp/rclcpp.hpp>
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nuturtle_control_interfaces/srv/config.hpp"
#include <numbers>
#include <string>
#include <cmath>
#include <chrono>

using namespace std::chrono_literals;

// Initialize params for testing

/// \brief Integration test that waits for a TF transform between odom and base_footprint.
///
/// This test:
/// - Creates a publisher for `joint_states`
/// - Creates a tf2_ros::Buffer and tf2_ros::TransformListener
/// - Publishes a JointState message repeatedly for up to 2 seconds
/// - Attempts to lookup the transform from `odom` (frame_id) to `base_footprint` (child_frame)
/// - Passes if the transform is received and equals the expected identity transform
TEST_CASE("tf listener")
{
auto node = rclcpp::Node::make_shared("odom_test_node");

// Create publishers
auto joint_pub = node->create_publisher<sensor_msgs::msg::JointState>(
"joint_states",
10
);

// Create TF listener
auto tf_buffer = std::make_unique<tf2_ros::Buffer>(node->get_clock());
auto tf_listener = std::make_unique<tf2_ros::TransformListener>(*tf_buffer);

// Define frames
std::string frame_id = "odom";
std::string child_frame = "base_footprint";

// Joint State msg
sensor_msgs::msg::JointState joint;
joint.header.frame_id = frame_id;

joint.name = std::vector<std::string>{"wheel_right", "wheel_left"};
joint.position = std::vector<double>{0.0, 0.0};
joint.velocity = std::vector<double>{0.0, 0.0};
joint.effort = std::vector<double>{0.0, 0.0};

// Test Success indicator
bool transform_recieved = false;

// Initialize transform msg
geometry_msgs::msg::TransformStamped t;

auto start = std::chrono::steady_clock::now();
auto duration = std::chrono::milliseconds(2000);

while (std::chrono::steady_clock::now() - start < duration)
{
    rclcpp::spin_some(node);
    joint.header.stamp = node->get_clock()->now();
    joint_pub->publish(joint);
    try
    {
        t = tf_buffer->lookupTransform(
            frame_id,
            child_frame,
            tf2::TimePointZero
        );
        transform_recieved = true;
        break;

    }
    catch (const std::exception &e) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

REQUIRE(transform_recieved);
REQUIRE(t.transform.translation.x == 0.0);
REQUIRE(t.transform.translation.y == 0.0);
REQUIRE(t.transform.translation.z == 0.0);
REQUIRE(t.transform.rotation.x == 0.0);
REQUIRE(t.transform.rotation.y == 0.0);
REQUIRE(t.transform.rotation.z == 0.0);
REQUIRE(t.transform.rotation.w == 1.0);
}

TEST_CASE("initial pose service")
{
auto node = rclcpp::Node::make_shared("odom_test_node");

auto start = std::chrono::steady_clock::now();
auto duration = std::chrono::milliseconds(2000);

auto client = node->create_client<nuturtle_control_interfaces::srv::Config>("initial_pose");

bool service_found = false;

while (
    std::chrono::steady_clock::now() - start < duration)
  {
    // Repeatedly check for the dummy service until its found
    if (client->wait_for_service(0s)) {
      service_found = true;
      break;
    }

    rclcpp::spin_some(node);
  }

REQUIRE(service_found);
}