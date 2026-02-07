#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <rclcpp/rclcpp.hpp>
#include "nuturtlebot_msgs/msg/wheel_commands.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "diff_drive.hpp"
#include <numbers>
#include <cmath>
#include <chrono>
#include 

// Intitialize params needed for testing
double vel_l;
double vel_r;
void wheel_callback(const nuturtlebot_msgs::msg::WheelCommands::SharedPtr msg)
{
    vel_l = msg->left_velocity;
    vel_r = msg->right_velocity;
}

TEST_CASE("cmd_vel Tests")
{
    // Create subscriber
    auto node = std::make_shared<rclcpp:Node>("cmd_vel_test_node");

    // Create publisher
    auto cmd_vel_pub = node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    std::optional
    auto sub = node->create_subcription<nuturtlebot_msgs::msg::WheelCommands>(
        "wheel_cmd",
        10,
        &wheel_callback
    );

    // CITATION [4]
    auto start = std::chrono::steady_clock::now();
    auto duration = std::chrono::milliseconds(500);
    // END CITATION

    SECTION("Pure Translation")
    {
    // Twist msg
    geometry_msgs::msg::Twist tw;
    tw.linear.x = 0.5;
    tw.angular.z = 0.0; // Pure translation

    // CITATION[4]
    while (std::chrono::steady_clock::now() - start < duration)
    // END CITATION
    {
        rclcpp::spin_some(node);
        cmd_vel_pub->publish(tw);
    }

    REQUIRE_THAT(vel_l, Catch::Matchers::WithinAbs(1.0, 1e-6));
    REQUIRE_THAT(vel_r, Catch::Matchers::WithinAbs(1.0, 1e-6));
    }

}