#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <rclcpp/rclcpp.hpp>
#include "nuturtlebot_msgs/msg/wheel_commands.hpp"
#include "nuturtlebot_msgs/msg/sensor_data.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "diff_drive.hpp"
#include <numbers>
#include <cmath>
#include <chrono>

// Intitialize params needed for testing
double vel_l;
double vel_r;
double pos_r;
double pos_l;
static bool got_msg = false;
static bool got_joint_msg = false;
void wheel_callback(const nuturtlebot_msgs::msg::WheelCommands::SharedPtr msg)
{
    got_msg = true;
    vel_l = msg->left_velocity;
    vel_r = msg->right_velocity;
}

void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    got_joint_msg = true;
    vel_r = msg->velocity[0];
    vel_l = msg->velocity[1];

    pos_r = msg->position[0];
    pos_l = msg->position[1];
}
TEST_CASE("cmd_vel Tests")
{
    auto node = std::make_shared<rclcpp::Node>("cmd_vel_test_node");

    // Create publishers
    auto cmd_vel_pub = node->create_publisher<geometry_msgs::msg::Twist>(
        "cmd_vel",
        10
    );

    auto sensor_pub = node->create_publisher<nuturtlebot_msgs::msg::SensorData>(
        "sensor_data",
        10
    );

    // Create subscribers
    auto sub = node->create_subscription<nuturtlebot_msgs::msg::WheelCommands>(
        "wheel_cmd",
        10,
        &wheel_callback
    );

    auto joint_sub = node->create_subscription<sensor_msgs::msg::JointState>(
        "joint_states",
        10,
        &joint_state_callback
    );

    SECTION("Pure Translation")
    {
    vel_l = 0.0;
    vel_r = 0.0;
    // Twist msg
    geometry_msgs::msg::Twist tw;
    tw.linear.x = 0.1;
    tw.angular.z = 0.0; // Pure translation

    // CITATION [4]
    auto start = std::chrono::steady_clock::now();
    auto duration = std::chrono::milliseconds(1000);
    // END CITATION

    // CITATION[4]
    while (std::chrono::steady_clock::now() - start < duration)
    // END CITATION
    {
        rclcpp::spin_some(node);
        cmd_vel_pub->publish(tw);
    }
    REQUIRE(got_msg);
    CAPTURE(vel_l, vel_r);
    REQUIRE_THAT(vel_l, Catch::Matchers::WithinAbs(3.0, 1e-6));
    REQUIRE_THAT(vel_r, Catch::Matchers::WithinAbs(3.0, 1e-6));
    }

    SECTION("Pure Rotation")
    {
    vel_l = 0.0;
    vel_r = 0.0;
    // Twist msg
    geometry_msgs::msg::Twist tw_rot;
    tw_rot.linear.x = 0.0;
    tw_rot.angular.z = 1.0; // Pure rotation

    // CITATION [4]
    auto start = std::chrono::steady_clock::now();
    auto duration = std::chrono::milliseconds(1000);
    // END CITATION

    // CITATION[4]
    while (std::chrono::steady_clock::now() - start < duration)
    // END CITATION
    {
        rclcpp::spin_some(node);
        cmd_vel_pub->publish(tw_rot);
    }
    CAPTURE(vel_l, vel_r);
    REQUIRE_THAT(vel_l, Catch::Matchers::WithinAbs(-2.0, 1e-6));
    REQUIRE_THAT(vel_r, Catch::Matchers::WithinAbs(2.0, 1e-6));
    }

    SECTION("Verify encoder data on sensors is converted to joint states")
    {
    vel_l = 0.0;
    vel_r = 0.0;
    pos_r = 0.0;
    pos_l = 0.0;
    nuturtlebot_msgs::msg::SensorData data;
    data.left_encoder = 100;
    data.right_encoder = 100;

    auto start = std::chrono::steady_clock::now();
    auto duration = std::chrono::milliseconds(1000);
    while (std::chrono::steady_clock::now() - start < duration)
    {
        rclcpp::spin_some(node);
        sensor_pub->publish(data);
    }
    REQUIRE(got_joint_msg);
    CAPTURE(vel_l, vel_r);
    CAPTURE(pos_l, pos_r);
    REQUIRE_THAT(pos_l, Catch::Matchers::WithinAbs(15.92356, 1e-5));
    REQUIRE_THAT(pos_r, Catch::Matchers::WithinAbs(15.92356, 1e-5));
    }

}