#include "geometry2d.hpp"
#include <istream>
#include <ostream>
namespace turtlelib {

Vector2D operator-(const Point2D & head, const Point2D & tail)
{
    return Vector2D{
        head.x - tail.x,
        head.y - tail.y
    };
}

Point2D operator+(const Point2D & tail, const Vector2D & disp)
{
    return Point2D{
        tail.x + disp.x,
        tail.y + disp.y
    };
}

std::istream & operator>>(std::istream & is, Point2D & p)
{
    bool parenth = false; //If there is a leading parenthesis, there must be a closing one
    if (is.peek() == '(') {
        is.get();
        parenth = true;
    }

    //read the x value
    if (!(is >> p.x)) {
        is.setstate(std::ios::failbit);
        return is;
    }

    if (is.peek() != ',') {
        is.setstate(std::ios::failbit);
        return is;
    }
    is.get(); //remove the comma

    //read the y value
    if (!(is >> p.y)) {
        is.setstate(std::ios::failbit);
        return is;
    }

    if (parenth) {
        if (is.peek() != ')') {
            is.setstate(std::ios::failbit);
            return is;
        }
        is.get();
    }
    return is;
}

// std::ostream & operator<<(std::ostream & os, const Vector2D & v)
}