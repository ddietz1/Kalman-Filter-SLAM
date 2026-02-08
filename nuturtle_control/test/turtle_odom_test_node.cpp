#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <rclcpp/rclcpp.hpp>
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <numbers>
#include <string>
#include <cmath>
#include <chrono>

// Initialize params for testing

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

// TEST_CASE("initial pose service")
// {
// auto node = rclcpp::Node::make_shared("odom_test_node");

// auto start = std::chrono::steady_clock::now();
// auto duration = std::chrono::milliseconds(2000);

// // Call service

// }