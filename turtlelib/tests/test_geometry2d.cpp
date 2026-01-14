#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "../include/geometry2d.hpp"
TEST_CASE("Vector2D operator works") {
    turtlelib::Point2D head = {1.0, 2.0};
    turtlelib::Point2D tail = {2.0, 3.5};
    turtlelib::Vector2D vec = head - tail;

    REQUIRE_THAT(vec.x, Catch::Matchers::WithinRel(-1.0, 0.01));
    REQUIRE_THAT(vec.y, Catch::Matchers::WithinRel(-1.5, 0.01));
}