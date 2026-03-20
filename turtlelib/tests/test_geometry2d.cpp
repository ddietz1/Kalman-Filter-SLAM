#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "geometry2d.hpp"
#include <iostream>
#include <sstream>
#include <numbers>
using turtlelib::Point2D;
using turtlelib::Vector2D;

TEST_CASE("Vector2D subtraction works") {
    Point2D head = {1.0, 2.0};
    Point2D tail = {2.0, 3.5};
    Vector2D vec = head - tail;

    REQUIRE_THAT(vec.x, Catch::Matchers::WithinRel(-1.0, 1e-6));
    REQUIRE_THAT(vec.y, Catch::Matchers::WithinRel(-1.5, 1e-6));
}

TEST_CASE("Point2D operator works") {
    Point2D tail = {1.0, 1.0};
    Vector2D disp = {3.0, 3.0};
    Point2D point = tail + disp;

    REQUIRE_THAT(point.x, Catch::Matchers::WithinRel(4.0, 1e-6));
    REQUIRE_THAT(point.y, Catch::Matchers::WithinRel(4.0, 1e-6));

}

TEST_CASE("Reads a Point2D from user input stream") {
    std::istringstream is ("(1.0, 3.0)");
    Point2D point;
    is >> point;

    REQUIRE_THAT(point.x, Catch::Matchers::WithinRel(1.0, 1e-6));
    REQUIRE_THAT(point.y, Catch::Matchers::WithinRel(3.0, 1e-6));
}

TEST_CASE("Vector addition to itself")
{
    Vector2D v{1.0, 1.0};
    Vector2D v_other{2.0, 2.0};

    v += v_other;
    REQUIRE_THAT(v.x, Catch::Matchers::WithinRel(3.0, 1e-6));
    REQUIRE_THAT(v.y, Catch::Matchers::WithinRel(3.0, 1e-6));
}

TEST_CASE("Vector subtraction to itself")
{
    Vector2D v{1.0, 1.0};
    Vector2D v_other{1.0, 0.0};

    v -= v_other;
    REQUIRE_THAT(v.x, Catch::Matchers::WithinRel(0.0, 1e-6));
    REQUIRE_THAT(v.y, Catch::Matchers::WithinRel(1.0, 1e-6));
}

TEST_CASE("Vector multiplication to itself")
{
    Vector2D v{1.0, 1.0};
    double s{3.0};

    v *= s;

    REQUIRE_THAT(v.x, Catch::Matchers::WithinRel(3.0, 1e-6));
    REQUIRE_THAT(v.y, Catch::Matchers::WithinRel(3.0, 1e-6));
}

TEST_CASE("Reads a Vector2D from user input stream") {
    std::istringstream is ("[2.9, 3.4]");
    Vector2D v;
    is >> v;

    REQUIRE_THAT(v.x, Catch::Matchers::WithinRel(2.9, 1e-6));
    REQUIRE_THAT(v.y, Catch::Matchers::WithinRel(3.4, 1e-6));
}

TEST_CASE("Output a Vector2D as a stream in the form [x, y]") {
    Vector2D v = {3.5, 1.5};
    std::ostringstream os;
    os << v;

    REQUIRE(os.str() == "[3.5,1.5]");
}

TEST_CASE("Normalize a vector") {
    Vector2D in = {4.0, 3.0};
    Vector2D normal = normalize(in);

    REQUIRE_THAT(normal.x, Catch::Matchers::WithinRel(0.8, 1e-6));
    REQUIRE_THAT(normal.y, Catch::Matchers::WithinRel(0.6, 1e-6));
}

TEST_CASE("Throw exception for the zero vector") {
    Vector2D in = {0.0, 0.0};

    REQUIRE_THROWS_AS(normalize(in), std::invalid_argument);
}

TEST_CASE("Vector subtraction", "[Vector2D]") {
    Vector2D v1{1.0, 1.5};
    Vector2D v2{0.0, 1.0};
    Vector2D v = v1 - v2;

    REQUIRE_THAT(v.x, Catch::Matchers::WithinAbs(1.0, 1e-6));
    REQUIRE_THAT(v.y, Catch::Matchers::WithinAbs(0.5, 1e-6));
}

TEST_CASE("Vector addition", "[Vector2D]") {
    Vector2D v1{1.0, 1.5};
    Vector2D v2{2.0, 1.0};
    Vector2D v = v1 + v2;
    REQUIRE_THAT(v.x, Catch::Matchers::WithinAbs(3.0, 1e-6));
    REQUIRE_THAT(v.y, Catch::Matchers::WithinAbs(2.5, 1e-6));
}

TEST_CASE("Vector Multiplicaiton", "[Vector2D]") {
    Vector2D v1{1.0, 1.5};
    double scalar{4.0};
    Vector2D v = v1 * scalar;

    REQUIRE_THAT(v.x, Catch::Matchers::WithinAbs(4.0, 1e-6));
    REQUIRE_THAT(v.y, Catch::Matchers::WithinAbs(6.0, 1e-6));
}

TEST_CASE("Dot product of two vectors", "[Vector2D]") {
    Vector2D v1{1.0, 1.5};
    Vector2D v2{2.0, 1.0};
    double d = dot(v1, v2);

    REQUIRE_THAT(d, Catch::Matchers::WithinAbs(3.5, 1e-6));
}

TEST_CASE("Magnitude of a vector", "[Vector2D]") {
    Vector2D v{4.0, 3.0};
    double mag = magnitude(v);

    REQUIRE_THAT(mag, Catch::Matchers::WithinAbs(5.0, 1e-6));
}

TEST_CASE("Angle between two vectors", "[Vector2D]") {
    Vector2D v1{1.0, 0.0};
    Vector2D v2{0.0, 1.0};
    double ang = angle(v1, v2);

    REQUIRE_THAT(ang, Catch::Matchers::WithinAbs(std::numbers::pi / 2, 1e-6));
}
