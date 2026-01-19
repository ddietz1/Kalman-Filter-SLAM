#include "se2d.hpp"
#include "geometry2d.hpp"
#include <istream>
#include <ostream>
#include <cmath>
#include <vector>
#include <array>
#include <numbers>

    /// \brief read the Twist2D in the format "<w [<unit>], x, y>" or as "w [<unit>] x y"
    /// The "" are not part of the input.
    /// The [<unit>] is optional and can be any string without spaces that starts with an r
    /// (for rad/s) and any string without spaces that starts with a d for deg/s)
    /// If the unit is omitted, assume rad/s.
    /// \param is [in/out] the istream to read from
    /// \param tw [out] the twist read from the stream
    /// \returns the istream is with the twist characters removed
namespace turtlelib {std::istream & operator>>(std::istream & is, Twist2D & tw)
{
    bool carrot = false;
    bool rad = true;
    bool deg = false;
    if (is.peek() == '<') {
        is.get();
        carrot = true;
    }
    if (!(is >> tw.omega)) {
        is.setstate(std::ios::failbit);
        return is;
    }
    // skip whitespace
    is >> std::ws; // Citation Chat GPT
    // This should take care of the comma as well
    if (is.peek() == 'r') {
        is.get();
        while (!(std::isspace(is.peek()))) {
            is.get();
        }
    }
    else if (is.peek() == 'd')
    {
        rad = false;
        deg = true;
        is.get();
        while (!(std::isspace(is.peek()))) {
            is.get();
        }
    }
    if (is.peek() == ',') {
        is.get();
    }
    if (!(is >> tw.x)) {
        is.setstate(std::ios::failbit);
        return is;
    }
    if (is.peek() == ',') {
        is.get();
    }
    if (!(is >> tw.y)) {
        is.setstate(std::ios::failbit);
        return is;
    }
    if (carrot) {
        if(!(is.peek() == '>')) {
            is.setstate(std::ios::failbit);
            return is;
        }
        else {
            is.get();
        }
    }
    if (deg) {
        // convert to radians
        tw.omega = tw.omega * (std::numbers::pi / 180);
    }
    return is;
}}

// Function to create a 3x3 transformation matrix
std::array<std::array<double, 3>, 3> Mat3(double theta_, turtlelib::Vector2D trans_) 
{
    return  {{
        {{std::cos(theta_), -std::sin(theta_), trans_.x}},
        {{std::sin(theta_), std::cos(theta_), trans_.y}},
        {{0.0, 0.0, 1.0}}
    }};
}
// ID Transform
turtlelib::Transform2D::Transform2D() : theta_(0.0), trans_{0.0, 0.0} {};

/// \brief create a transformation that is a pure translation
/// \param trans - the vector by which to translate
turtlelib::Transform2D::Transform2D(Vector2D trans) : theta_(0.0), trans_{trans.x, trans.y} {};

/// \brief create a pure rotation
/// \param radians - angle of the rotation, in radians
turtlelib::Transform2D::Transform2D(double radians) : theta_(radians), trans_{0.0, 0.0} {};

/// \brief Create a transformation with a translational and rotational
/// component
/// \param trans - the translation
/// \param radians - the rotation, in radians
turtlelib::Transform2D::Transform2D(Vector2D trans, double radians)
: theta_(radians), trans_{trans.x, trans.y} {};

/// \brief apply a transformation to a 2D Point
/// \param p the point to transform
/// \return a point in the new coordinate system
turtlelib::Point2D turtlelib::Transform2D::operator()(turtlelib::Point2D p) const
{
    const double cos = std::cos(theta_);
    const double sin = std::sin(theta_);
    return {
        cos * p.x - sin * p.y + trans_.x,
        sin * p.x + cos * p.y + trans_.y
    };

}

/// \brief apply a transformation to a 2D Vector
/// \param v - the vector to transform
/// \return a vector in the new coordinate system
turtlelib::Vector2D turtlelib::Transform2D::operator()(Vector2D v) const
{
    const double cos = std::cos(theta_);
    const double sin = std::sin(theta_);
    return {
        cos * v.x - sin * v.y,
        sin * v.x + cos * v.y
    };
}

/// \brief apply a transformation to a Twist2D (e.g. using the adjoint)
/// \param v - the twist to transform
/// \return a twist in the new coordinate system
turtlelib::Twist2D turtlelib::Transform2D::operator()(Twist2D v) const
{
    // construct the adjoint, 3x3 for SE2
    const double cos = std::cos(theta_);
    const double sin = std::sin(theta_);
    double AdT21 = trans_.y;
    double AdT22 = cos;
    double AdT23 = -sin;
    double AdT31 = -trans_.x;
    double AdT32 = sin;
    double AdT33 = cos;
    // bottom row is just 0, 0, 1
    Twist2D new_v;
    new_v.omega = v.omega;
    new_v.x = v.omega * AdT21 + v.x * AdT22 + v.y * AdT23;
    new_v.y = v.omega * AdT31 + v.x * AdT32 + v.y * AdT33;
    return new_v;

}

/// \brief invert the transformation
/// \return the inverse transformation.
turtlelib::Transform2D turtlelib::Transform2D::inv() const
{
    const double cos = std::cos(theta_);
    const double sin = std::sin(theta_);
    Vector2D inv_translation = {(-cos * trans_.x - sin * trans_.y), (sin * trans_.x - cos * trans_.y)};
    double inv_theta = -theta_;
    Transform2D inv(inv_translation, inv_theta);
    return inv;
}

/// \brief compose this transform with another and store the result
/// in this object
/// \param rhs - the first transform to apply
/// \return a reference to the newly transformed operator
turtlelib::Transform2D & turtlelib::Transform2D::operator*=(const Transform2D & rhs)
{
    const double cos = std::cos(theta_);
    const double sin = std::sin(theta_);

    // Rotational component first
    Vector2D rhs_rotated{
        cos * rhs.trans_.x - sin * rhs.trans_.y,
        sin * rhs.trans_.x + cos * rhs.trans_.y
    };

    // Translational component second
    trans_.x += rhs_rotated.x;
    trans_.y += rhs_rotated.y;
    theta_ += rhs.theta_;

    // Citation Chat GPT, told me about 'this'
    return *this;
}
/// \brief multiply two transforms together, returning their composition
/// \param lhs - the left hand operand
/// \param rhs - the right hand operand
/// \return the composition of the two transforms
/// HINT: This function should be implemented in terms of *=
turtlelib::Transform2D turtlelib::operator*(turtlelib::Transform2D lhs, const turtlelib::Transform2D & rhs)
{
    lhs *= rhs;
    return lhs;
}

/// \brief the translational component of the transform
/// \return the x,y translation
turtlelib::Vector2D turtlelib::Transform2D::translation() const
{
    return trans_;
}

/// \brief get the angular displacement of the transform
/// \return the angular displacement, in radians
double turtlelib::Transform2D::rotation() const
{
    return theta_;
}

/// \brief Read a transformation from stdin
/// Should be able to read input either as:
///  "theta [<unit>] dx dy" (i.e., three numbers separated by whitespace, angle assumed to be radians)
//   "{<angle> [<unit>], <x>, <y>}" (as output by std::format)
///  [<unit>] is optional and can be any string without spaces that starts with a d for deg or r for rad
///  If [<unit>] is omitted, assume the unit is radians
std::istream & turtlelib::operator>>(std::istream & is, turtlelib::Transform2D & tf)
{
    bool brace = false;
    bool rad = true;
    Vector2D v;
    double theta;
    if (is.peek() == '{') {
        brace = true;
        is.get();
    }
    if (brace == false) {
        if(!(is >> theta)) {
            is.setstate(std::ios::failbit);
            return is;
        }
        is >> std::ws;
        if (is.peek() == 'r') {
        is.get();
        while (!(std::isspace(is.peek()))) {
            is.get();
        }
        }
        else if (is.peek() == 'd') {
            rad = false;
            is.get();
            while (!(std::isspace(is.peek()))) {
            is.get();
        }
        is >> std::ws;
        }
        if (!(is >> v.x)) {
            is.setstate(std::ios::failbit);
            return is;
        }
        is >> std::ws;
        if (!(is >> v.y)) {
            is.setstate(std::ios::failbit);
            return is;
        }
    }
    else if (brace == true) {
        if (is.peek() == '<') {
            is.get();
        }
        else {
            is.setstate(std::ios::failbit);
            return is;
        }
        if (!(is >> theta)) {
            is.setstate(std::ios::failbit);
            return is;
        }
        if (is.peek() == '>') {
            is.get();
        }
        else {
            is.setstate(std::ios::failbit);
            return is;
        }
        is >> std::ws;
        if (is.peek() == 'r') {
        is.get();
        while (!(std::isspace(is.peek()))) {
            is.get();
        }
        }
        else if (is.peek() == 'd') {
            rad = false;
            is.get();
            while (!(std::isspace(is.peek()))) {
            is.get();
        }
        }
        is >> std::ws;
        if (is.peek() == '<') {
            is.get();
        }
        else {
            is.setstate(std::ios::failbit);
            return is;
        }
        if (!(is >> v.x)) {
            is.setstate(std::ios::failbit);
            return is;
        }
        if (is.peek() == '>') {
            is.get();
        }
        else {
            is.setstate(std::ios::failbit);
            return is;
        }
        if (is.peek() == ',') {
            is.get();
        }
        else {
            is.setstate(std::ios::failbit);
            return is;
        }
        is >> std::ws;
        if (is.peek() == '<') {
            is.get();
        }
        else {
            is.setstate(std::ios::failbit);
            return is;
        }
        if (!(is >> v.y)) {
            is.setstate(std::ios::failbit);
            return is;
        }
        if (is.peek() == '>') {
            is.get();
        }
        else {
            is.setstate(std::ios::failbit);
            return is;
        }
        if (is.peek() == '}') {
        is.get();
        }
        else {
            is.setstate(std::ios::failbit);
            return is;
        }
    }
    if (rad == false) {
        theta = theta * (std::numbers::pi / 180);
    }
    tf = turtlelib::Transform2D(turtlelib::Vector2D{v.x, v.y}, theta);
    return is;
}

/// \brief see std::formatter for the Transform2D
// template<class CharT>
// friend struct std::formatter<Transform2D, CharT>;