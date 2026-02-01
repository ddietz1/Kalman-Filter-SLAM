#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "diff_drive.hpp"
#include "se2d.hpp"
#include <numbers>
#include <cmath>
using namespace turtlelib;

TEST_CASE("Straight line driving")
{
    // Create a Diff Drive object
    DiffDrive bot({0.0, 0.0}, {{0.0, 0.0}, 0.0}, 1.0, 2.0);
    // Twist2D tw = {0.0, 2.0, 0.0}; // Body twist with positive x velocity
    SECTION("Drive forward")
    {
        WheelCoord phi{2.0, 2.0};

        bot.update_config(phi);
        WheelCoord new_phi = bot.track_wheel_pos();
        Transform2D new_config = bot.track_bot_config();
        Vector2D trans = new_config.translation();
        double theta = new_config.rotation();

        REQUIRE_THAT(new_phi.left, Catch::Matchers::WithinAbs(2.0, 1e-6));
        REQUIRE_THAT(new_phi.right, Catch::Matchers::WithinAbs(2.0, 1e-6));
        REQUIRE_THAT(trans.x, Catch::Matchers::WithinAbs(2.0, 1e-6));
        REQUIRE_THAT(trans.y, Catch::Matchers::WithinAbs(0.0, 1e-6));
        REQUIRE_THAT(theta, Catch::Matchers::WithinAbs(0.0, 1e-6));
    }
    SECTION("Drive Backward")
    {
        WheelCoord phi{-3.0, -3.0};
        bot.update_config(phi);
        WheelCoord new_phi = bot.track_wheel_pos();
        Transform2D new_config = bot.track_bot_config();
        Vector2D trans = new_config.translation();
        double theta = new_config.rotation();

        REQUIRE_THAT(new_phi.left, Catch::Matchers::WithinAbs(-3.0, 1e-6));
        REQUIRE_THAT(new_phi.right, Catch::Matchers::WithinAbs(-3.0, 1e-6));
        REQUIRE_THAT(trans.x, Catch::Matchers::WithinAbs(-3.0, 1e-6));
        REQUIRE_THAT(trans.y, Catch::Matchers::WithinAbs(0.0, 1e-6));
        REQUIRE_THAT(theta, Catch::Matchers::WithinAbs(0.0, 1e-6));
    }
}

TEST_CASE("Pure Rotation")
{
    DiffDrive bot({0.0, 0.0}, {{0.0, 0.0}, 0.0}, 1.0, 2.0);
    SECTION("Forward(Left)")
    {
        WheelCoord phi{2.0, -2.0};
        bot.update_config(phi);
        WheelCoord new_phi = bot.track_wheel_pos();
        Transform2D new_config = bot.track_bot_config();
        Vector2D trans = new_config.translation();
        double theta = new_config.rotation();

        REQUIRE_THAT(new_phi.left, Catch::Matchers::WithinAbs(-2.0, 1e-6));
        REQUIRE_THAT(new_phi.right, Catch::Matchers::WithinAbs(2.0, 1e-6));
        REQUIRE_THAT(trans.x, Catch::Matchers::WithinAbs(0.0, 1e-6));
        REQUIRE_THAT(trans.y, Catch::Matchers::WithinAbs(0.0, 1e-6));
        REQUIRE_THAT(theta, Catch::Matchers::WithinAbs(2.0, 1e-6));
    }
    SECTION("Backward(spin right)")
    {
        WheelCoord phi{-2.0, 2.0};
        bot.update_config(phi);
        WheelCoord new_phi = bot.track_wheel_pos();
        Transform2D new_config = bot.track_bot_config();
        Vector2D trans = new_config.translation();
        double theta = new_config.rotation();

        REQUIRE_THAT(new_phi.left, Catch::Matchers::WithinAbs(2.0, 1e-6));
        REQUIRE_THAT(new_phi.right, Catch::Matchers::WithinAbs(-2.0, 1e-6));
        REQUIRE_THAT(trans.x, Catch::Matchers::WithinAbs(0.0, 1e-6));
        REQUIRE_THAT(trans.y, Catch::Matchers::WithinAbs(0.0, 1e-6));
        REQUIRE_THAT(theta, Catch::Matchers::WithinAbs(-2.0, 1e-6));
    }
}

TEST_CASE("Following an arc")
{
    DiffDrive bot({0.0, 0.0}, {{0.0, 0.0}, std::numbers::pi / 2}, 1.0, 2.0);
    SECTION("Follow an arc drifting left")
    {
        WheelCoord phi{4.0, 2.0};
        bot.update_config(phi);
        Transform2D new_config = bot.track_bot_config();
        Vector2D trans = new_config.translation();
        double theta = new_config.rotation();

        REQUIRE_THAT(trans.x, Catch::Matchers::WithinAbs(-3*(1 - std::cos(1.0)), 1e-6));
        REQUIRE_THAT(trans.y, Catch::Matchers::WithinAbs(3*std::sin(1.0), 1e-6));
        REQUIRE_THAT(theta, Catch::Matchers::WithinAbs((std::numbers::pi / 2) + 1.0, 1e-6));
    }

    SECTION("Follow an arc drifting right")
    {
        DiffDrive bot({0.0, 0.0}, {{0.0, 0.0}, std::numbers::pi / 2}, 1.0, 2.0);
        WheelCoord phi{1.0, 4.0};
        bot.update_config(phi);
        Transform2D new_config = bot.track_bot_config();
        Vector2D trans = new_config.translation();
        double theta = new_config.rotation();

        REQUIRE_THAT(trans.x, Catch::Matchers::WithinAbs((5.0/3.0)*(1 - std::cos(1.5)), 1e-6));
        REQUIRE_THAT(trans.y, Catch::Matchers::WithinAbs((5.0/3.0)*std::sin(1.5), 1e-6));
        REQUIRE_THAT(theta, Catch::Matchers::WithinAbs((std::numbers::pi / 2) - 1.5, 1e-6));
    }
}

TEST_CASE("Impossible Twist")
{
    DiffDrive bot({0.0, 0.0}, {{0.0, 0.0}, std::numbers::pi / 2}, 1.0, 2.0);
    Twist2D tw{1.0, 1.0, 1.0};

    CHECK_THROWS(bot.compute_wheel_velocity(tw));
}
