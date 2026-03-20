#include "../include/svg.hpp"
#include <sstream>
#include <string>
#include <ostream>
#include <istream>
#include <iostream>
#include <fstream>
#include <format>
#include <print>

int main()
{
  using turtlelib::normalize;
  using turtlelib::Transform2D;
  using turtlelib::Twist2D;
  using turtlelib::Point2D;
  using turtlelib::Vector2D;
  using turtlelib::Svg;
  Transform2D Ta({0.0, 0.0}, 0.0);
  Transform2D Tab;
  Transform2D Tbc;
  std::cerr
                                                                                                                   <<
    "Enter a transform in the following format: theta [<unit>] dx dy OR {<angle> [<unit>], <x>, <y>}"
                                                                                                                   <<
    '\n';
  if (!(std::cin >> Tab)) {
    std::cerr << "Failed to read Tab\n";
    return 1;
  }
  std::cerr
                                                                                                                   <<
    "Enter aother transform in the same format: theta [<unit>] dx dy OR {<angle> [<unit>], <x>, <y>}"
                                                                                                                   <<
    '\n';
    // std::cin >> Tbc;
  if (!(std::cin >> Tbc)) {
    std::cerr << "Failed to read Tab\n";
    return 1;
  }
    // Compute other frames
    // Use inv for Tba and Tcb
  Transform2D Tba = Tab.inv();
  Transform2D Tcb = Tbc.inv();

    // Use * operator for other transforms
    // Tac = Tab * Tbc
  Transform2D Tac = Tab * Tbc;
  Transform2D Tca = Tab.inv();

  Transform2D Tb = Ta * Tab;

  Transform2D Tc = Ta * Tac;

  std::println("Tab is {:R}", Tab);
  std::println("Tba is {:R}", Tba);
  std::println("Tbc is {:D}", Tbc);
  std::println("Tcb is {:D}", Tcb);
  std::println("Tac is {:R}", Tac);
  std::println("Tca is {:D}", Tca);

  Twist2D tw{1.0, 2.0, 3.0};

  std::println("Twist is {}", tw);

  Point2D p{};

  std::println(std::cerr, "Enter a point in the following format: x, y OR [x, y]");
  std::cin >> p;

  Point2D Pa = Ta(p);
  Point2D Pb = Tb(p);
  Point2D Pc = Tc(p);

  std::println("Point A is {}", Pa);
  std::println("Point B is {}", Pb);
  std::println("Point C is {}", Pc);

  Vector2D v;
  std::println(std::cerr, "Enter a vector in the following format: x, y OR [x, y]");
  std::cin >> v;
  Vector2D Vb = Tb(v);
  Vector2D Vb_norm = normalize(Vb);
  Point2D zero = {0.0, 0.0};

  Vector2D Va = Ta(Vb);
  Vector2D Vc = Tc(Vb);

  std::println("Vector B expressed in frame a is {}", Va);
  std::println("Vector B expressed in frame c is {}", Vc);

    // draw in svg file
  Svg svg;
  std::ofstream out("/tmp/frames.svg");
  svg.write_header(out);
  svg.coordinateFrame(out, Ta, "frame T_a");
  svg.coordinateFrame(out, Tb, "frame T_b");
  svg.coordinateFrame(out, Tc, "frame T_c");
  svg.drawPoint(out, Pa, "purple");
  svg.drawPoint(out, Pb, "brown");
  svg.drawPoint(out, Pc, "orange");
  svg.drawVector(out, zero, Vb, "brown");
  svg.drawVector(out, zero, Vb_norm, "black");
  svg.drawVector(out, zero, Va, "purple");
  svg.drawVector(out, zero, Vc, "orange");
  svg.write_footer(out);
  out.close();
  return 0;
}
