#include "nuslam/circle_algorithm.hpp"
#include <cmath>
#include <print>

using turtlelib::Point2D;

double calculateMean(const std::vector<double> vect)
{
  double sum = std::accumulate(vect.begin(), vect.end(), 0.0);
  double mean = sum / vect.size();
  return mean;
}

// CITATION [18]
double calculateStandardDeviation(const std::vector<double> vect, double mean)
{
  double standardDeviation = 0.0;
  for (size_t i = 0; i < vect.size(); ++i) {
    standardDeviation += pow(vect[i] - mean, 2);
  }
  return sqrt(standardDeviation / vect.size());
}
// END CITATION

PointDouble segment_cluster(const std::vector<Point2D> cluster)
{
  return {cluster.front(), cluster.back()};
}

bool is_Circle(const std::vector<Point2D> cluster)
{
  std::vector<double> thetas;
  PointDouble endpoints = segment_cluster(cluster);
  // Compute long arc
  Point2D p2 = endpoints.last;
  Point2D p1 = endpoints.first;
  double C = sqrt((p2.x - p1.x) * (p2.x - p1.x) + (p2.y - p1.y) * (p2.y - p1.y));

  // Start at 1 and end at the second to last element since that would make a and b zero
  for (size_t i = 1; i + 1 < cluster.size(); i++) {
    // Compute angle between endpoints and point using law of cosines
    Point2D p = cluster[i];
    // angle between p and p1
    double a = sqrt((p.x - p1.x) * (p.x - p1.x) + (p.y - p1.y) * (p.y - p1.y));
    std::cout << "a is " << a << std::endl;
    // angle between p and p2
    double b = sqrt((p.x - p2.x) * (p.x - p2.x) + (p.y - p2.y) * (p.y - p2.y));
    std::cout << "b is " << b << std::endl;
    // compute angle
    double theta = std::acos((a * a + b * b - C * C) / (2.0 * a * b)) * (180.0 / M_PI); // degrees
    thetas.push_back(theta);
  }
  // Compute mean and SD
  double mean = calculateMean(thetas);
  std::cout << "mean is " << mean << std::endl;
  double SD = calculateStandardDeviation(thetas, mean);
  // convert to radians
  SD *= (M_PI / 180.0);
  std::cout << "SD " << SD << std::endl;
//   if ((SD < 5.55) && (mean < 170.0) && (mean > 1.0)) {
//     return true;
//   }
//   return false;
  return true;
}

void clear_bad_clusters(std::vector<std::vector<float>> & clustered_points)
{
// loop through clustered points to reject ones that are too small
  for (size_t i = 0; i < clustered_points.size(); i++) {
    if (clustered_points[i].empty()) {
      continue;
    }
    if (clustered_points[i].size() < 6) { // 6 since the vector contains angles and distances
      clustered_points[i].clear();
    }
  }
}

// CITATION [19]
std::optional<circle> computeCircle(std::vector<Point2D> clustered_points)
// END CITATION
{
// First find the mean of the x and y coordinates of the point cloud
  std::vector<double> x_vals;
  std::vector<double> y_vals;
  std::vector<double> x_shifted;
  std::vector<double> y_shifted;
  for (size_t i = 0; i < clustered_points.size(); i++) {
    x_vals.push_back(clustered_points[i].x);
    y_vals.push_back(clustered_points[i].y);
  }
  auto x_bar = calculateMean(x_vals);
  auto y_bar = calculateMean(y_vals);

  std::vector<double> z_vals;
// Shift the coordinates so that the centroid is at the origin and compute zi
  for (size_t i = 0; i < clustered_points.size(); i++) {
    // Compute Z
    auto x_i = clustered_points[i].x - x_bar;
    auto y_i = clustered_points[i].y - y_bar;
    auto z_i = std::pow(x_i, 2) + std::pow(y_i, 2);
    x_shifted.push_back(x_i);
    y_shifted.push_back(y_i);
    z_vals.push_back(z_i);
  }

// compute mean of z
  auto z_bar = calculateMean(z_vals);
  auto n = clustered_points.size();
// Form a data matrix
  arma::mat Z;
  Z = arma::zeros(n, 4);
  for (size_t i = 0; i < clustered_points.size(); i++) {
    Z(i, 0) = z_vals[i];
    Z(i, 1) = x_shifted[i];
    Z(i, 2) = y_shifted[i];
    Z(i, 3) = 1;
  }

// Form a moment matrix
  arma::mat M = (1 / n) * Z.t() * Z;

// Contraint Matrix
  arma::mat H = {
    {8 * z_bar, 0, 0, 2},
    {0, 1, 0, 0},
    {0, 0, 1, 0},
    {2, 0, 0, 0}
  };

// Inverse contraint
  arma::mat H_inv = H.i();

// Compute Singular Value Decomposition of matrix Z
  arma::mat U;
  arma::mat V;
  arma::vec s;
  arma::vec A;
  arma::vec A_star;
  bool success = arma::svd(U, s, V, Z);

  if (success) {
    if (s[3] > 1e-12) {
    // Find the eigenvalues and eigenvectors of Q = YH-1Y
    // CITATION [20]
      arma::mat sig = arma::diagmat(s);
      arma::mat Y = V * sig * V.t();
    // END CITATION
      arma::mat Q = Y * H_inv * Y.t();
      arma::vec eigenvals;
      arma::mat eigenvecs;
      arma::eig_sym(eigenvals, eigenvecs, Q);
    // eigenvalues are sorted in ascending order, need to find the first nonzero
      for (size_t i = 0; i < eigenvals.size(); i++) {
        if (eigenvals(i) > 0) {
          A_star = eigenvecs.col(i);
          break;
        }
      }
    // Solve for A, YA = A_star
      A = arma::solve(Y, A_star);
    } else {
    // Let A be the 4th column of the V matrix
      A = V.col(3);
    }

    // Solve circle equation
    double a = -A[1] / (2 * A[0]);
    double b = -A[2] / (2 * A[0]);
    double R_square = (std::pow(A[1], 2) + std::pow(A[2],
      2) - (4 * A[0] * A[3])) / (4 * std::pow(A[0], 2));
    // Compute radius
    double radius = sqrt(R_square);
    if ((radius < 0.01) || (radius > 100.0)) {
    // CITATION [19]
      return std::nullopt;
    // END CITATION
    }
    circle circ{{a + x_bar, b + y_bar}, radius};
    return circ;
  } else {
    return std::nullopt;
  }
}
