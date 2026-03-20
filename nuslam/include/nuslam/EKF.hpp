/// \file
/// \brief Mathematics functions for the Extended Kalman Filter.
#include <armadillo>
#include <string>
#include <vector>
#include "diff_drive.hpp"
#include "geometry2d.hpp"
#include "angle.hpp"

using turtlelib::Twist2D;
using turtlelib::Transform2D;

class EKF {
public:
  /// \brief            Class constructor
  /// \param T          Transform2D object representing the initial pose of the robot
  /// \param state_size total size of the state vector(robot + landmarks)
  /// \param Q_val      Noise value
  /// \param R_val      Noise value
  /// \param num_obs    Total number of landmarks for the state to track
  EKF(
    const Transform2D T, int state_size_, double Q_val, double R_val, int num_obs,
    double threshold);

  /// \brief Prediction function: updates the robot state and covariance matrix based for a given twist
  /// \param tw Twist2D object
  void predict(const Twist2D tw);

  /// \brief     Correction function: Computes Kalman gain and updates the robot state and covariance
  ///            matrix for each landmark seen by the LIDAR sensor
  /// \param id  Landmark identifier
  /// @param r   Measured distance to the landmark
  /// @param phi Measured angle between the robot and the landmark
  void correct(int id, double r, double phi);

  /// \brief      Correction function: Performs the same as the correct function but with unknown data association
  void correct_unknown(double r, double phi);

  /// \brief Function for returning the current robot pose
  arma::vec return_pose();

  std::vector<double> landmark_pos(const int j);

private:
  int state_size_;
  double Q_val;
  double R_val;
  arma::vec robot_state_;
  arma::mat P_mat_;
  arma::mat Q_;
  arma::mat R_;
  std::unordered_map<int, bool> landmark_seen_;
  std::unordered_map<int, int> landmark_counts_;
  std::unordered_map<int, int> id_to_index_;
  int num_obs_;
  double threshold;
};
