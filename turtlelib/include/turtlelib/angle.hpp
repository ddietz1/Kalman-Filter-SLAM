#ifndef TURTLELIB_ANGLE_HPP_INCLUDE_GUARD
#define TURTLELIB_ANGLE_HPP_INCLUDE_GUARD

/// \brief Functions for handling angles
/// NOTE: Include any needed header files here
#include <numbers>
#include <print>
#include <stdio.h>
#include <iostream>
#include <string>
#include <cmath>

namespace turtlelib
{
    /// \brief Approximately compare two floating-point numbers using
    ///        an absolute comparison
    /// \param d1 A number to compare
    /// \param d2 A second number to compare
    /// \param epsilon Absolute threshold required for equality
    /// \return true if abs(d1 - d2) < epsilon
    constexpr bool almost_equal(double d1, double d2, double epsilon=1.0e-12)
    {
        // HINT: This function must be implemented in the header file in order to be
        // used by other modules, because it is constexpr.
        // constexpr means that the function can be computed at compile time
        // if given compile-time constants as input, and therefore
        // it's definition must be visible in any compilation unit that uses it.
        bool equal = false;
        if (std::abs(d1 - d2) < epsilon) {
            equal = true;
        }
        return equal;
    }

    /// \brief Convert degrees to radians
    /// \param deg Angle in degrees
    /// \returns The equivalent angle in radians
    constexpr double deg2rad(double deg)
    {
        // HINT: C++20 #include<numbers> defines standard values
        // for many mathematical constants. Prior to C++20 you
        // would need to define your own constant for pi.
        // You should use the standardized value now
        using std::numbers::pi;
        double angle{};
        angle = deg * (pi / 180);
        return angle;
    }

    /// \brief Convert radians to degrees
    /// \param rad  Angle in radians
    /// \returns The equivalent angle in degrees
    constexpr double rad2deg(double rad)
    {
        using std::numbers::pi;
        double angle{};
        angle = rad * (180 / pi);
        return angle;
    }

    /// \brief Wrap an angle to (-PI, PI]
    /// \param rad Angle in radians
    /// \return An equivalent angle the range (-PI, PI]

    constexpr double normalize_angle(double rad)
    {
        // NOTE: You will receive partial credit only if this function uses loops.
        double angle{};
        angle = std::atan2(std::sin(rad), std::cos(rad));
        return angle;
    }

    void converter() {
        double angle{};
        std::string unit{};
        double converted_normal_angle{};
        std::string other_unit{};
        std::cout << "Enter an angle: <angle> <deg|rad>, (CTRL-D to exit)\n" << '\n';
        std::cin >> angle;
        std::cin >> unit;
        while (std::cin)
        {
        if (unit == "deg") {
            converted_normal_angle = deg2rad(angle);
            converted_normal_angle = normalize_angle(converted_normal_angle);
            other_unit = "rad";
        }
        else if (unit == "rad") {
            // Normalize first
            converted_normal_angle = normalize_angle(angle);
            converted_normal_angle = rad2deg(converted_normal_angle);
            other_unit = "deg";
        }
        else {
            std::cout << "Invalid input: please enter <angle> <deg|rad>, (CTRL-D to exit)\n" << '\n';
        }
        }
        std::print("{angle}, {unit}, is {converted_normal_angle}, {other_unit}", angle, unit, converted_normal_angle, other_unit);
    }

    /// static_assertions test compile time assumptions.
    /// These tests can provide assurance that your code is correct at compile time!
    static_assert(almost_equal(0, 0), "is_zero failed");
    /// TASK: Write (at least) the following tests:
    /// 1. Compare two numbers where almost_equal is true or false depending on the epsilon argument
    ///    almost_equal(x, y, e1) == true
    ///    almost_equal(x, y, e2) == false
    /// 2. Compare negative and positive numbers that should not be equal
    /// 3. Compare negative and positive numbers that should be equal
    static_assert(almost_equal(1.0001, 1.0002, 0.0001), "Larger epsilon succeded");

    static_assert(almost_equal(1.0001, 1.0002, 0.00001) == false, "Smaller epsilon failed");

    static_assert(almost_equal(-25, 25) == false, "Opposite sign numbers failed");

    static_assert(almost_equal(-0, 0, 3), "Opposite sign numbers succeded");

    static_assert(almost_equal(deg2rad(0.0), 0.0), "deg2rad failed");
    /// TASK: Write at least 4 additional tests for deg2rad. Include at least one negative angle
    /// HINT: It helps to use angles where there is a simple known formula (e.g., 30 degrees)
    static_assert(deg2rad(30) == std::numbers::pi / 6);

    static_assert(deg2rad(-30) == -std::numbers::pi / 6);

    static_assert(deg2rad(60) == std::numbers::pi / 3);

    static_assert(deg2rad(180) == std::numbers::pi);

    static_assert(almost_equal(rad2deg(0.0), 0.0), "rad2deg) failed");
    /// TASK: Write at least 4 additional tests for rad2deg. Include at least one negative angle
    /// HINT: It helps to use angles where there is a simple known formula (e.g., 30 degrees)
    static_assert(rad2deg(std::numbers::pi) == 180);

    static_assert(rad2deg(-std::numbers::pi) == -180);

    static_assert(rad2deg(std::numbers::pi/6) == 30);

    static_assert(rad2deg(std::numbers::pi/3) == 60);

    static_assert(almost_equal(normalize_angle(0.0), 0.0), "norm_angle failed");
    static_assert(almost_equal(normalize_angle(std::numbers::pi), std::numbers::pi), "norm_angle failed");
    static_assert(almost_equal(normalize_angle(-std::numbers::pi), std::numbers::pi), "norm_angle failed");
    /// Task: Write at least 8 additional tests for normalize_angle. This function is absolutely critical, so you want to get it right!
    /// Include at least once case  where the angle > 5.0*pi and one where the angle < -5.0*pi
    /// Also include: pi, -pi, -pi/4.0, 3*pi/2, and -5*pi/2.
    using std::numbers::pi;
    static_assert(normalize_angle(pi) == pi, "Normalize pi failed");
    static_assert(normalize_angle(-pi) == -pi, "Normalize -pi failed");
    
    static_assert(normalize_angle(-pi/4.0) == -pi/4, "Normalize -pi/4 failed");
    static_assert(normalize_angle(6.0 * pi) == 0, "Normalize 6pi failed");

    static_assert(normalize_angle(-7.0 * pi) == -pi, "Normalize -7pi failed");
    static_assert(normalize_angle(3*pi/2) == -pi/2, "Normalize 3pi/2 failed");

    static_assert(normalize_angle(-5*pi/2) == -pi/2, "Normalize -5pi/2 failed");
    static_assert(normalize_angle(9*pi/4) == pi/4, "Normalize pi/4 failed");

}
#endif
