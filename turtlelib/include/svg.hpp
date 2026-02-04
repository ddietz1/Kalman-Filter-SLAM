#include "geometry2d.hpp"
#include "se2d.hpp"
#include <sstream>
#include <string>
/// \file
/// \brief Generates an svg file with a point, vector, and coordinate frame
namespace turtlelib
{
    /// \brief Writes the svg file with the components, header, and footer
    class Svg
    {
    public:
        Svg();
        // Your API allows writing incorrect SVG files: for example
        // I could call write_header() twice
        // functions that don't modify the object state shoudl be const
        // your object has no state so it should all be const
        // taking references to non-const in these functions is generally incorrect in most cases
        // overall this class, as written, would make more sense as just a collection of free
        // functions since you are not maintaining any invariant, or as static members

        
        /// \brief write the header necessary for a proper svg file
        /// @param out the svg file stream
        void write_header(std::ostream& out);

        /// \brief write the footer necessary for a proper svg file
        /// @param out the svg file stream
        void write_footer(std::ostream& out);

        /// \brief Draw a point in the svg file
        /// @param out svg file stream
        /// @param p 2 dimensional point object
        /// @param color color the point will be in the svg output
        void drawPoint(std::ostream& out, Point2D& p, const std::string& color = "black");

        /// \brief Draw a vector in the svg file
        /// @param out svg file stream
        /// @param p 2 dimensional point object, will act as the start point of the vector
        /// @param v 2 dimensional vector object
        /// @param color color the vector will be in the svg output
        void drawVector(std::ostream& out, Point2D& p, Vector2D& v, const std::string& color = "black");

        /// \brief Draw a coordinate frame in the svg file consisting of two vectors
        /// @param out svg file stream
        /// @param tf Transform2D object
        /// @param name The name to appear underneath the frame in the svg output
        void coordinateFrame(std::ostream& out, Transform2D& tf, const std::string& name);

        /// \brief Converts a 2D point into SVG Viewbox coordinates
        /// @param p Point2D object to be converted
        Point2D point_to_svg(Point2D& p);

        /// \brief Converts a 2D vector into SVG Viewbox coordinates
        /// @param v Vector2D object to be converted
        Vector2D vec_to_svg(Vector2D& v);
    };
}
