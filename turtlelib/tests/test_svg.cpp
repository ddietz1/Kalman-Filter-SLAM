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
    std::ofstream out("test.svg");
    std::string name{"frame a"};
    Transform2D tf({2.0, 3.0}, 4.0);
    svg.write_header(out);
    svg.coordinateFrame(out, tf, name);
    out.close();
}