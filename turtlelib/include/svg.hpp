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
        void drawPoint(Point2D& p, const std::string& color = "black");

        void drawVector(Point2D& p, Vector2D& v, const std::string& color = "black");

        void coordinateFrame(Vector2D& x, Vector2D& y, const std::string& text);

    };
}