#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "../include/se2d.hpp"
#include "../include/geometry2d.hpp"
#include "../include/svg.hpp"
#include <iostream>
#include <sstream>
#include <numbers>
#include <fstream>
using namespace turtlelib;

TEST_CASE("Generate an svg file for a transform") {

    Svg svg;
    std::ofstream out("/tmp/frames.svg");
    // std::string name{"frame a"};
    // Transform2D tf({2.0, 3.0}, 90);
    Point2D p{1.0, 0.0};
    Point2D g{0.0, 0.0};
    Vector2D v{2.0, 0.0};
    Transform2D tf({0.0, 3.0}, std::numbers::pi * 2);
    svg.write_header(out);
    svg.drawPoint(out, p, "red");
    svg.drawPoint(out, g, "green");
    svg.drawVector(out, p, v);
    svg.coordinateFrame(out, tf, "frame b");
    svg.write_footer(out);
    out.close();
}
