#include "geometry2d.hpp"
#include <istream>
#include <ostream>
#include <cmath>
namespace turtlelib {

Vector2D operator-(const Point2D & head, const Point2D & tail)
{
    return Vector2D{
        head.x - tail.x,
        head.y - tail.y
    };
}

Vector2D normalize(Vector2D in)
{
    // Get magnitude of the vector
    double mag_v = std::sqrt(in.x*in.x + in.y*in.y);
    if (mag_v == 0.0) {
        throw std::invalid_argument("Cannot normalize the zero vector!");
    }
    Vector2D normal = {in.x / mag_v, in.y / mag_v};
    return normal;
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
    // Chat GPT helped me with the parenthesis bool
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

std::istream & operator>>(std::istream & is, Vector2D & v)
{
    bool parenth = false; //If there is a leading parenthesis, there must be a closing one
    if (is.peek() == '[') {
        is.get();
        parenth = true;
    }

    //read the x value
    if (!(is >> v.x)) {
        is.setstate(std::ios::failbit);
        return is;
    }

    if (is.peek() != ',') {
        is.setstate(std::ios::failbit);
        return is;
    }
    is.get(); //remove the comma

    //read the y value
    if (!(is >> v.y)) {
        is.setstate(std::ios::failbit);
        return is;
    }

    if (parenth) {
        if (is.peek() != ']') {
            is.setstate(std::ios::failbit);
            return is;
        }
        is.get();
    }
    return is;
}


std::ostream & operator<<(std::ostream & os, const Vector2D & v)
{
    os << '[' << v.x << ',' << v.y << ']';
    return os;
}
}

