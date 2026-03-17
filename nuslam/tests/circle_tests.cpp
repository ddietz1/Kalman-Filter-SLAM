#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "nuslam/circle_algorithm.hpp"
#include <numbers>

using turtlelib::Point2D;
// Testing my compute_circle function that outputs center and radius
TEST_CASE("Compute Circle")
{
    SECTION("Test 1")
    {
        std::vector<Point2D> pts{{1, 7}, {2, 6}, {5, 8}, {7, 7}, {9, 5}, {3, 7}};
        auto circ = computeCircle(pts);

        REQUIRE_THAT(circ.value().center.x, Catch::Matchers::WithinAbs(4.615482, 1e-4));
        REQUIRE_THAT(circ.value().center.y, Catch::Matchers::WithinAbs(2.807354, 1e-4));
        REQUIRE_THAT(circ.value().radius, Catch::Matchers::WithinAbs(4.8275, 1e-4));
    }

    SECTION("Test 2")
    {
        std::vector<Point2D> pts2{{-1, 0}, {-0.3, -0.06}, {0.3, 0.1}, {1, 0}};
        auto circ2 = computeCircle(pts2);

        REQUIRE_THAT(circ2.value().center.x, Catch::Matchers::WithinAbs(0.4908357, 1e-4));
        REQUIRE_THAT(circ2.value().center.y, Catch::Matchers::WithinAbs(-22.15212, 1e-4));
        REQUIRE_THAT(circ2.value().radius, Catch::Matchers::WithinAbs(22.17979, 1e-4));
    }
}

// Testing my is_circle function that determines if a given cluster is a circle
TEST_CASE("Is Circle")
{
    std::vector<Point2D> pts{{1, 7}, {2, 6}, {5, 8}, {7, 7}, {9, 5}, {3, 7}};
    std::vector<Point2D> pts2{{-1, 0}, {-0.3, -0.06}, {0.3, 0.1}, {1, 0}};
    auto circle = is_Circle(pts);
    auto circle2 = is_Circle(pts2);

    REQUIRE(circle);
    REQUIRE(circle2);
}
