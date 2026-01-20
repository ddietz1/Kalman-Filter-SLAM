#include "geometry2d.hpp"
#include "se2d.hpp"
#include "svg.hpp"
#include <sstream>
#include <string>
#include <fstream>
#include <print>
#include <format>
#include <iostream>
constexpr double pixel_per_in{96.0};
constexpr double frame_x0{816.0 / 2};
constexpr double frame_y0{1056.0 / 2};
namespace turtlelib
{
    Svg::Svg()
    {
    }
    // Citation [4]
    Point2D Svg::point_to_svg(Point2D& p)
    {
        double x_svg = frame_x0 + p.x * pixel_per_in;
        double y_svg = frame_y0 + p.y * pixel_per_in;
        Point2D p_svg{x_svg, y_svg};
        return p_svg;
    }
    // End Citation

    Vector2D Svg::vec_to_svg(Vector2D& v)
    {
        double x_svg = frame_x0 + v.x * pixel_per_in;
        double y_svg = frame_y0 + v.y * pixel_per_in;
        Vector2D v_svg{x_svg, y_svg};
        return v_svg;
    }
    void Svg::write_header(std::ostream& out)
    {
        // Citation [4]
        // Header line
        out << "<svg width=\"8.500000in\" height=\"11.000000in\" "
            << "viewBox=\"0 0 816.000000 1056.000000\" "
            << "xmlns=\"http://www.w3.org/2000/svg\">\n";

        // <defs> block
        out << "<defs>\n";
        out << "  <marker\n";
        out << "     style=\"overflow:visible\"\n";
        out << "     id=\"Arrow1Sstart\"\n";
        out << "     refX=\"0.0\"\n";
        out << "     refY=\"0.0\"\n";
        out << "     orient=\"auto\">\n";
        out << "       <path\n";
        out << "         transform=\"scale(0.2) translate(6,0)\"\n";
        out << "         style=\"fill-rule:evenodd;fill:context-stroke;stroke:context-stroke;stroke-width:1.0pt\"\n";
        out << "         d=\"M 0.0,0.0 L 5.0,-5.0 L -12.5,0.0 L 5.0,5.0 L 0.0,0.0 z \"\n";
        out << "         />\n";
        out << "    </marker>\n";
        out << "</defs>\n";
    }
        // End Citation

    void Svg::write_footer(std::ostream& out)
    {
        out << "</svg>";
    }

    void Svg::drawPoint(std::ostream& out, Point2D& p, const std::string& color)
    {
        // Citation [4]
        Point2D p_svg = point_to_svg(p);
        out << "<circle cx=\"" << p_svg.x
        << "\" cy=\"" << p_svg.y
        << "\" r=\"" << 3
        << "\" stroke=\"" << color
        << "\" fill=\"" << color
        << "\" stroke-width=\"1\" />\n";
    }
        // End Citation [4]

    void Svg::drawVector(std::ostream& out, Point2D& p, Vector2D& v, const std::string& color)
    {
        Point2D p_svg = point_to_svg(p);
        Vector2D v_svg = vec_to_svg(v);
        // p is the tail
        // v is the head
        out << "<line x1=\"" << v_svg.x
        << "\" x2=\"" << p_svg.x
        << "\" y1=\"" << v_svg.y
        << "\" y2=\"" << p_svg.y
        << "\" stroke=\"" << color
        << "\" stroke-width=\"5\" marker-start=\"url(#Arrow1Sstart)\" />\n";
    }

    void Svg::coordinateFrame(std::ostream& out, Transform2D& tf, const std::string& name)
    {
        // Use transform to define the frame, the transform is such that the tf from the origin
        // would be coincident with this frame

        // Now we gotta convert this to two vectors
        // x and y coord of the transform is the origin of the frame
        // x2s and y2s should be the same, bc the tails need to be coincident
        // build two vectors using the same tail
        
        Vector2D vec = tf.translation(); // will be x2 and y2 for both vectors
        Point2D tail{vec.x, vec.y};

        double vector_len{2.0}; 

        // We know that the x axis vector starts at (6, 0)
        // We can transform that with our helper func
        Vector2D x_axis_world{vector_len, 0.0}; // This is wrong
        Vector2D y_axis_world{0.0, vector_len};
        Vector2D x_axis_body = tf(x_axis_world);
        Vector2D y_axis_body = tf(y_axis_world);

        Point2D Xtip_world{tail.x + x_axis_body.x, tail.y + x_axis_body.y};
        Point2D Ytip_world{tail.x + y_axis_body.x, tail.y + y_axis_body.y};

        Point2D tail_svg = point_to_svg(tail);
        Point2D trans_x_svg = point_to_svg(Xtip_world);
        Point2D trans_y_svg = point_to_svg(Ytip_world);

        out << "<g>\n";
        out << "<line x1=\"" << trans_x_svg.x
        << "\" x2=\"" << tail_svg.x
        << "\" y1=\"" << trans_x_svg.y
        << "\" y2=\"" << tail_svg.y
        << "\" stroke=\"" << "red"
        << "\" stroke-width=\"5\" marker-start=\"url(#Arrow1Sstart)\" />\n";

        out << "<line x1=\"" << trans_y_svg.x
        << "\" x2=\"" << tail_svg.x
        << "\" y1=\"" << trans_y_svg.y
        << "\" y2=\"" << tail_svg.y
        << "\" stroke=\"" << "green"
        << "\" stroke-width=\"5\" marker-start=\"url(#Arrow1Sstart)\" />\n";

        out << "<text x=\"" << tail_svg.x
        << "\" y=\"" << tail_svg.y
        << "\">{" << name
        << "}</text>\n";
        out << "</g>\n";
    }
}
