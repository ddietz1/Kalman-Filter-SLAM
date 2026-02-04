#ifndef TURTLELIB_SE2_INCLUDE_GUARD_HPP
#define TURTLELIB_SE2_INCLUDE_GUARD_HPP
/// \file
/// \brief Two-dimensional rigid body transformations.


#include<iosfwd>
#include"geometry2d.hpp"
#include<format>
#include<istream>
/// NOTE: Include other needed headers here


namespace turtlelib
{

    /// \brief represent a 2-Dimensional twist
    struct Twist2D
    {
        /// \brief the angular velocity
        double omega = 0.0;

        /// \brief the linear x velocity
        double x = 0.0;

        /// \brief the linear y velocity
        double y = 0.0;
    };


    /// \brief read the Twist2D in the format "<w [<unit>], x, y>" or as "w [<unit>] x y"
    /// The "" are not part of the input.
    /// The [<unit>] is optional and can be any string without spaces that starts with an r
    /// (for rad/s) and any string without spaces that starts with a d for deg/s)
    /// If the unit is omitted, assume rad/s.
    /// \param is [in/out] the istream to read from
    /// \param tw [out] the twist read from the stream
    /// \returns the istream is with the twist characters removed
    std::istream & operator>>(std::istream & is, Twist2D & tw);


    /// \brief a rigid body transformation in 2 dimensions
    class Transform2D
    {
    public:
        /// \brief Create an identity transformation
        Transform2D();

        /// \brief create a transformation that is a pure translation
        /// \param trans - the vector by which to translate
        explicit Transform2D(Vector2D trans);

        /// \brief create a pure rotation
        /// \param radians - angle of the rotation, in radians
        explicit Transform2D(double radians);

        /// \brief Create a transformation with a translational and rotational
        /// component
        /// \param trans - the translation
        /// \param radians - the rotation, in radians
        Transform2D(Vector2D trans, double radians);

        /// \brief apply a transformation to a 2D Point
        /// \param p the point to transform
        /// \return a point in the new coordinate system
        Point2D operator()(Point2D p) const;

        /// \brief apply a transformation to a 2D Vector
        /// \param v - the vector to transform
        /// \return a vector in the new coordinate system
        Vector2D operator()(Vector2D v) const;

        /// \brief apply a transformation to a Twist2D (e.g. using the adjoint)
        /// \param v - the twist to transform
        /// \return a twist in the new coordinate system
        Twist2D operator()(Twist2D v) const;

        /// \brief invert the transformation
        /// \return the inverse transformation.
        Transform2D inv() const;

        /// \brief compose this transform with another and store the result
        /// in this object
        /// \param rhs - the first transform to apply
        /// \return a reference to the newly transformed operator
        Transform2D & operator*=(const Transform2D & rhs);

        /// \brief the translational component of the transform
        /// \return the x,y translation
        Vector2D translation() const;

        /// \brief get the angular displacement of the transform
        /// \return the angular displacement, in radians
        double rotation() const;

        /// \brief see std::formatter for the Transform2D
        // template<class CharT>
        // friend struct std::formatter<Transform2D, CharT>;

    private:
        double theta_;
        Vector2D trans_;
    };


    /// \brief Read a transformation from stdin
    /// Should be able to read input either as:
    ///  "theta [<unit>] dx dy" (i.e., three numbers separated by whitespace, angle assumed to be radians)
    //   "{<angle> [<unit>], <x>, <y>}" (as output by std::format)
    ///  "{<angle> [<unit>], <x>, <y>}" (as output by std::format)
    ///  [<unit>] is optional and can be any string without spaces that starts with a d for deg or r for rad
    ///  If [<unit>] is omitted, assume the unit is radians
    std::istream & operator>>(std::istream & is, Transform2D & tf);

    /// \brief multiply two transforms together, returning their composition
    /// \param lhs - the left hand operand
    /// \param rhs - the right hand operand
    /// \return the composition of the two transforms
    /// HINT: This function should be implemented in terms of *=
    Transform2D operator*(Transform2D lhs, const Transform2D & rhs);

}

/// \brief A formatter for Transform2D
/// Creates a string representation of a Transform2D
/// as "{<angle> [<unit>], <x> <y>}"
/// An R at the beginning of the format-spec makes [<unit>] rad
/// A D  at the beginning of the format-spec makes [<unit>] deg
/// No R or D means no unit is printed but the angle is in radians.
///
/// After the optional "unit specifier" all double
/// format-spec values are accepted and apply to all numbers that
/// are put into the string
template<class CharT>
struct std::formatter<turtlelib::Transform2D, CharT>
{
    // we use doubles not floats, should use the double formatter
    std::formatter<float, CharT> float_formattter;
    bool unit = false;
    bool rad = true;
    // template<typename FormatContext>
    constexpr auto parse(auto& ctx)
    {
    auto it = ctx.begin();
    auto end = ctx.end();

    // Empty spec: "{}"
    while(it != end && *it != '}') {
        if(*it == 'D' || *it == 'd') {
            unit = true;
            rad = false;
        }
        else if (*it == 'R' || *it == 'r') {
            unit = true;
            rad = true;
        }
        ++it;
    }
    return it;
    }

    auto format(const turtlelib::Transform2D& T, auto & ctx) const{
        turtlelib::Vector2D v = T.translation();
        double theta = T.rotation();
        // should be using the floating point format specified, not overriding with your own choice here
        if(unit && rad==false){
            return std::format_to(ctx.out(), "{{<{:.5f}> degrees, <{:.5f}>, <{:.5f}>}}", theta, v.x, v.y);
        }
        else if(unit && rad){
            return std::format_to(ctx.out(), "{{<{:.5f}> radians, <{:.5f}>, <{:.5f}>}}", theta, v.x, v.y);
        }
        else{
            return std::format_to(ctx.out(), "{{<{:.5f}>, <{:.5f}>, <{:.5f}>}}", theta, v.x, v.y);
        }
    }
};

// /// \brief print the Twist2D as "<w [<unit>], x, y>"
// /// An R at the beginning of the format-spec makes [<unit>] rad/s
// /// A  D at the beginning of the format-spec makes [<unit>] deg/s
// /// No R or D means no unit is printed but the w is taken to be in rad/s
// ///
// /// After the optional "unit specifier" all double
// /// format-spec values are accepted and apply to all numbers inserted
// /// into the string.
template<class CharT>
struct std::formatter<turtlelib::Twist2D, CharT>
{
    // use double formatter
    std::formatter<float, CharT> float_formatter;
    bool deg = false;
    bool unit = false;
    constexpr auto parse(auto & ctx) {
        auto it = ctx.begin();
        auto end = ctx.end();
        while (it != end && *it != '}') {
            if (*it == 'D' || *it == 'd') {
                // Set unit for formater:
                deg = true;
                unit = true;
            }
            else if (*it == 'R' || *it == 'r') {
                deg = false;
                unit = true;
            }
            ++it;
        }
        return it;
    }
    auto format(const turtlelib::Twist2D & tw, auto & fmt_ctx) const {
        // overriding the choice of floating point format here
        if (deg && unit) {
            return std::format_to(fmt_ctx.out(), "<{:.5f} deg/s, {:.5f}, {:.5f}>", tw.omega, tw.x, tw.y);
        }
        else if (deg == false && unit){
            return std::format_to(fmt_ctx.out(), "<{:.5f} rad/s, {:.5f}, {:.5f}>", tw.omega, tw.x, tw.y);
        }
        else {
            return std::format_to(fmt_ctx.out(), "<{:.5f}, {:.5f}, {:.5f}>", tw.omega, tw.x, tw.y);
        }
    }
};
#endif
