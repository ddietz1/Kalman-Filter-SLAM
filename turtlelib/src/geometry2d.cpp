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

Vector2D operator-(const Vector2D & v1, const Vector2D & v2)
{
    return Vector2D{
        v1.x - v2.x,
        v1.y - v2.y
    };
}

Vector2D operator+(const Vector2D & v1, const Vector2D & v2)
{
    return Vector2D{
        v1.x + v2.x,
        v1.y + v2.y
    };
}

Vector2D operator*(const Vector2D & v, const double scalar)
{
    return Vector2D{
        v.x * scalar,
        v.y * scalar
    };
}

Vector2D & Vector2D::operator+=(const Vector2D & rhs)
{
    x = x + rhs.x;
    y = y + rhs.y;
    return *this;
}

Vector2D & Vector2D::operator-=(const Vector2D & rhs)
{
    x = x - rhs.x;
    y = y - rhs.y;
    return *this;
}

Vector2D & Vector2D::operator*=(const double s)
{
    x *= s;
    y *= s;
    return *this;
}

double dot(const Vector2D & v1, const Vector2D & v2)
{
    return double{v1.x * v2.x + v1.y * v2.y};
}

double magnitude(const Vector2D & v)
{
    return double{std::sqrt(v.x * v.x + v.y * v.y)};
}

double angle(const Vector2D & v1, const Vector2D & v2)
{
    double mag_v1 = magnitude(v1);
    double mag_v2 = magnitude(v2);
    double product = dot(v1, v2);
    return double{std::acos(product / (mag_v1 * mag_v2))};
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
    // Citation [3]
    bool parenth = false; //If there is a leading parenthesis, there must be a closing one
    if (is.peek() == '(') {
        is.get();
        parenth = true;
    }
    // End Citation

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

