/// \file
/// \brief Mathematics functions for circle fitting.
#include <armadillo>
#include <string>
#include <vector>
#include "diff_drive.hpp"
#include "geometry2d.hpp"
#include "angle.hpp"
#include <optional>

using turtlelib::Point2D;

struct PointDouble
{
  Point2D first;
  Point2D last;
};

struct circle
{
  Point2D center;
  double radius;
};

std::optional<circle> computeCircle(std::vector<Point2D> clustered_points);

void clear_bad_clusters(std::vector<std::vector<Point2D>> & clustered_points);

/// \brief Compute mean and standard deviation of the angles between the endpoints and each point in the cluster to determine if its a circle
/// \param cluster
/// \returns Vector2D containing mean and SD for a given cluster
bool is_Circle(const std::vector<Point2D> cluster);

/// \brief Locate and return the endpoints of a given cluster
/// \param cluster std::vector of laserScan distances
/// \return Vector2D containing the first and last points in the cluster
PointDouble segment_cluster(const std::vector<Point2D> cluster);

/// \brief Calcualate the standard deviation of a vector
/// \param vect vector containing angle values
/// \param mean mean of the vector
/// \return Standard Deviation
double calculateStandardDeviation(const std::vector<double> vect, double mean);

double calculateMean(const std::vector<double> vect);
