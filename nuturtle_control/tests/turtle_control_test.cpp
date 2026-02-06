#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <rclcpp/rclcpp.hpp>
#include "nuturtlebot_msgs/msg/wheel_commands.hpp"
#include "diff_drive.hpp"
#include <numbers>
#include <cmath>
#include <chrono>

using namespace turtlelib;

TEST_CASE("cmd_vel Tests")
{
    DiffDrive bot({0.0, 0.0}, {{0.0, 0.0}, 0.0}, 1.0, 2.0);

    // Create subscriber
    auto node = std::make_shared<rclcpp:Node>("Test_node");

    auto sub = node->create_subcription<nuturtlebot_msgs::msg::WheelCommands>("wheel_cmd", 10, wheel_callback)

    auto wheel_callback()
    SECTION("Pure translation")
    {

    }
}