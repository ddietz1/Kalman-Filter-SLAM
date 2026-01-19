#include "geometry2d.hpp"
#include "se2d.hpp"
#include <sstream>
#include <string>
namespace turtlelib
{
    class Svg
    {
    public:
        Svg();
        void write_header(std::ostream& out);

        void write_footer(std::ostream& out);

        void drawPoint(std::ostream& out, Point2D& p, const std::string& color = "black");

        void drawVector(std::ostream& out, Point2D& p, Vector2D& v, const std::string& color = "black");

        void coordinateFrame(std::ostream& out, Transform2D& tf, const std::string& name);

        Point2D point_to_svg(Point2D& p);

        Vector2D vec_to_svg(Vector2D& v);
    };
}