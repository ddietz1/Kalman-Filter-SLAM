#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "se2d.hpp"
#include "geometry2d.hpp"
#include <iostream>
#include <sstream>
#include <numbers>
using turtlelib::Vector2D;
using turtlelib::Transform2D;
using turtlelib::Twist2D;
using turtlelib::Point2D;

TEST_CASE("Read the Twist2D in the proper format and remove the twist characters", "[Twist]") { // Derek, Dietz
    std::istringstream is ("<1.0 deg, 2.0, 3.0>");
    Twist2D tw;
    is >> tw;

    REQUIRE_THAT(tw.omega, Catch::Matchers::WithinRel(1.0 * std::numbers::pi / 180, 1e-6));
    REQUIRE_THAT(tw.x, Catch::Matchers::WithinRel(2.0, 1e-6));
    REQUIRE_THAT(tw.y, Catch::Matchers::WithinRel(3.0, 1e-6));
}

TEST_CASE("Read a Transform2D in the proper format") { // Derek, Dietz
    std::istringstream is1 ("3.0 deg 2.0 4.0");
    std::istringstream is2 ("{<9.0> rad, <2.0>, <3.0>}");
    Transform2D tf;
    Transform2D tf2;
    is1 >> tf;
    is2 >> tf2;
    double angle = tf.rotation();
    Vector2D trans = tf.translation();
    double angle1 = tf2.rotation();
    Vector2D trans1 = tf2.translation();
    
    REQUIRE_THAT(angle, Catch::Matchers::WithinAbs(3.0 * std::numbers::pi / 180, 1e-6));
    REQUIRE_THAT(trans.x, Catch::Matchers::WithinAbs(2.0, 1e-6));
    REQUIRE_THAT(trans.y, Catch::Matchers::WithinAbs(4.0, 1e-6));

    REQUIRE_THAT(angle1, Catch::Matchers::WithinAbs(9.0, 1e-6));
    REQUIRE_THAT(trans1.x, Catch::Matchers::WithinAbs(2.0, 1e-6));
    REQUIRE_THAT(trans1.y, Catch::Matchers::WithinAbs(3.0, 1e-6));
}

TEST_CASE("Create an ID transformation", "[Transform]") { // Derek, Dietz
    Transform2D T;
    Point2D p{1.0, 1.0};
    Point2D q = T(p);

    REQUIRE_THAT(q.x, Catch::Matchers::WithinAbs(1.0, 1e-6));
    REQUIRE_THAT(q.y, Catch::Matchers::WithinAbs(1.0, 1e-6));

}

TEST_CASE("Create a transformation that is a pure translation", "[Transform]") { // Derek, Dietz
    Transform2D T({2.0, 2.0});
    Point2D p{1.0, 1.0};
    Point2D q = T(p);

    REQUIRE_THAT(q.x, Catch::Matchers::WithinRel(3.0, 1e-6));
    REQUIRE_THAT(q.y, Catch::Matchers::WithinRel(3.0, 1e-6));
}

TEST_CASE("Create a transformation that is a pure rotation 90 deg about z axis", "[Transform]") { // Derek, Dietz
    Transform2D T(std::numbers::pi / 2);
    Vector2D v{1.0, 0.0};
    Vector2D c = T(v);

    REQUIRE_THAT(c.x, Catch::Matchers::WithinAbs(0.0, 1e-6));
    REQUIRE_THAT(c.y, Catch::Matchers::WithinRel(1.0, 1e-6));
}

TEST_CASE("Create a transformation that is a pure rotation -180 deg about z axis", "[Transform]") { // Derek, Dietz
    Transform2D T(-std::numbers::pi);
    Vector2D v{1.0, 0.0};
    Vector2D c = T(v);

    REQUIRE_THAT(c.x, Catch::Matchers::WithinRel(-1.0, 1e-6));
    REQUIRE_THAT(c.y, Catch::Matchers::WithinAbs(0.0, 1e-6));
}

TEST_CASE("Create a transformation with a translational and rotational component", "[Transform]") { // Derek, Dietz
    Transform2D T({1.5, 3.0}, std::numbers::pi / 2);
    Point2D p{1.0, 2.0};
    Point2D c = T(p);

    REQUIRE_THAT(c.x, Catch::Matchers::WithinRel(-0.5, 1e-6));
    REQUIRE_THAT(c.y, Catch::Matchers::WithinRel(4.0, 1e-6));
}

TEST_CASE("apply a transformation to a Twist2D", "[Transform]") { // Derek, Dietz
    Twist2D t{1.0, 1.0, 2.0};
    Transform2D T({1.0, -1.0}, std::numbers::pi / 2);
    Twist2D out = T(t);

    REQUIRE_THAT(out.omega, Catch::Matchers::WithinAbs(1.0, 1e-6));
    REQUIRE_THAT(out.x, Catch::Matchers::WithinAbs(-3.0, 1e-6));
    REQUIRE_THAT(out.y, Catch::Matchers::WithinAbs(0.0, 1e-6));
}

TEST_CASE("invert the transformation", "[Transform]") { // Derek, Dietz
    Transform2D T({2.0, 1.0}, std::numbers::pi / 2);
    Transform2D t = T.inv();
    Point2D p{1.0, -1.0};
    Point2D q = t(p);
    double angle = t.rotation();

    REQUIRE_THAT(q.x, Catch::Matchers::WithinRel(-2.0, 1e-6));
    REQUIRE_THAT(q.y, Catch::Matchers::WithinRel(1.0, 1e-6));
    REQUIRE_THAT(angle, Catch::Matchers::WithinAbs(-std::numbers::pi / 2, 1e-6));
}

TEST_CASE("Get the translational and rotational components from the transform", "[Transform]") { // Derek, Dietz
    Transform2D T({1.0, 2.0}, 5.0);
    Vector2D v = T.translation();
    double r = T.rotation();

    REQUIRE_THAT(v.x, Catch::Matchers::WithinRel(1.0, 1e-6));
    REQUIRE_THAT(v.y, Catch::Matchers::WithinRel(2.0, 1e-6));
    REQUIRE_THAT(r, Catch::Matchers::WithinAbs(5.0, 1e-6));
}

TEST_CASE("Test Transform multiplication", "[Transform]") { // Derek, Dietz
    Transform2D T({1.0, 2.0}, std::numbers::pi);
    Transform2D T2({4.0, 3.0}, std::numbers::pi / 2);
    Transform2D T3 = T * T2;

    Vector2D v = T3.translation();
    double angle = T3.rotation();

    REQUIRE_THAT(v.x, Catch::Matchers::WithinAbs(-3.0, 1e-6));
    REQUIRE_THAT(v.y, Catch::Matchers::WithinAbs(-1.0, 1e-6));
    REQUIRE_THAT(angle, Catch::Matchers::WithinRel(3*std::numbers::pi / 2, 1e-6));
}

TEST_CASE("Apply a Transform to a 2D vector", "[Transform]") { // Derek, Dietz
    Transform2D T({1.0, 2.0}, std::numbers::pi / 2);
    Vector2D v{3.0, 2.0};
    Vector2D new_v = T(v);

    REQUIRE_THAT(new_v.x, Catch::Matchers::WithinAbs(-2.0, 1e-6));
    REQUIRE_THAT(new_v.y, Catch::Matchers::WithinAbs(3.0, 1e-6));
}

TEST_CASE("Transform2D Applied to Twist2D", "[Transform2D]") // Rob, Zhu
{
    SECTION("Pure Translation Applied")
    {
        Transform2D tf(Vector2D{1.0, 2.0});

        Twist2D tw;
        tw.omega = 2.0;
        tw.x = 3.0;
        tw.y = 5.0;

        auto result = tf(tw);

        REQUIRE_THAT(result.omega, Catch::Matchers::WithinAbs(2.0, 1e-6));
        REQUIRE_THAT(result.x, Catch::Matchers::WithinAbs(7.0, 1e-6));
        REQUIRE_THAT(result.y, Catch::Matchers::WithinAbs(3.0, 1e-6));
    }

    SECTION("Pure Rotation Applied")
    {
        turtlelib::Transform2D tf(std::numbers::pi / 2.0);

        turtlelib::Twist2D tw;
        tw.omega = 1.0;
        tw.x = 1.0;
        tw.y = 0.0;

        auto result = tf(tw);

        REQUIRE_THAT(result.omega, Catch::Matchers::WithinAbs(1.0, 1e-6));
        REQUIRE_THAT(result.x, Catch::Matchers::WithinAbs(0.0, 1e-6));
        REQUIRE_THAT(result.y, Catch::Matchers::WithinAbs(1.0, 1e-6));
    }
}

TEST_CASE("Pure translation", "Integrate_Twist") {
    Twist2D tw{0.0, 0.5, 1.0};
    Transform2D Tb;
    Transform2D T = Tb.integrate_twist(tw);
    Vector2D v = T.translation();
    double rot = T.rotation();

    REQUIRE_THAT(v.x, Catch::Matchers::WithinAbs(0.5, 1e-6));
    REQUIRE_THAT(v.y, Catch::Matchers::WithinAbs(1.0, 1e-6));
    REQUIRE_THAT(rot, Catch::Matchers::WithinAbs(0.0, 1e-6));
}

TEST_CASE("Pure rotation", "Integrate_Twist") {
    Twist2D tw{std::numbers::pi, 0.0, 0.0};
    Transform2D Tb;
    Transform2D T = Tb.integrate_twist(tw);
    Vector2D v = T.translation();
    double rot = T.rotation();

    REQUIRE_THAT(v.x, Catch::Matchers::WithinAbs(0.0, 1e-6));
    REQUIRE_THAT(v.y, Catch::Matchers::WithinAbs(0.0, 1e-6));
    REQUIRE_THAT(rot, Catch::Matchers::WithinAbs(std::numbers::pi, 1e-6));
}

TEST_CASE("rotation and translation", "Integrate_Twist") {
    Twist2D tw{std::numbers::pi, 0.5, 1.0};
    Transform2D Tb;
    Transform2D T = Tb.integrate_twist(tw);
    Vector2D v = T.translation();
    double rot = T.rotation();

    REQUIRE_THAT(v.x, Catch::Matchers::WithinAbs(-2 / std::numbers::pi, 1e-6));
    REQUIRE_THAT(v.y, Catch::Matchers::WithinAbs(1 / std::numbers::pi, 1e-6));
    REQUIRE_THAT(rot, Catch::Matchers::WithinAbs(std::numbers::pi, 1e-6));
}