#include "angle.hpp"
#include <numbers>
#include <print>
#include <stdio.h>
#include <iostream>
#include <string>
#include <cmath>
void converter() {
    using namespace turtlelib; // no nusing namespace
    double angle{}; // should be defined nearest to where it's used.  it's not needed outside the scope of the while loop
    std::string unit{};
    double converted_normal_angle{};
    std::string other_unit{};
    while (std::cin)
    {
    std::cout << "Enter an angle: <angle> <deg|rad>, (CTRL-D to exit)\n" << '\n';
    std::cin >> angle;
    std::cin >> unit;
    if (unit == "deg") {
        converted_normal_angle = deg2rad(angle);
        converted_normal_angle = normalize_angle(converted_normal_angle);
        other_unit = "rad";
        std::println("{} {} is {:.3f} {}", angle, unit, converted_normal_angle, other_unit);
    }
    else if (unit == "rad") {
        // Normalize first
        converted_normal_angle = normalize_angle(angle);
        converted_normal_angle = rad2deg(converted_normal_angle);
        other_unit = "deg";
        std::println("{} {} is {:.3f} {}", angle, unit, converted_normal_angle, other_unit);
    }
    else {
        std::cout << "Invalid input: please enter <angle> <deg|rad>, (CTRL-D to exit)\n" << '\n';
    }
    }
}

int main() {
    converter();
}
