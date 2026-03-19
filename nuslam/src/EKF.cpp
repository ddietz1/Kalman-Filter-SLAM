#include "nuslam/EKF.hpp"
#include <cmath>

using turtlelib::almost_equal;
using turtlelib::Transform2D;

// Create instance of the class EKF
EKF::EKF(Transform2D T, int state_size, double Q_val, double R_val, int num_obs, double threshold)
: state_size_(state_size),
  Q_val(Q_val),
  R_val(R_val),
  robot_state_(arma::zeros(state_size)),
  P_mat_(arma::zeros(state_size, state_size)),
  Q_(arma::eye(state_size, state_size)),
  R_(arma::eye(2, 2)),
  num_obs_(num_obs),
  threshold(threshold)
{
    // Initialize robot state vector
  robot_state_[0] = T.translation().x;
  robot_state_[1] = T.translation().y;
  robot_state_[2] = T.rotation();

    // Create Q and R matrices
  Q_ *= Q_val;
  Q_.submat(3, 3, state_size - 1, state_size - 1).zeros();
  R_ *= R_val;

    // Initialize P_mat
  P_mat_.submat(3, 3, state_size - 1, state_size - 1) =
    arma::eye(2 * num_obs, 2 * num_obs) * 1e6;   // Initialize P_mat with large values to avoid singularity

  std::ofstream log("/tmp/ekf_debug.txt", std::ios::trunc);
}

void EKF::predict(const Twist2D tw)
{
  bool zero_angle = false;

    // Check if the Twist is zero
  if (almost_equal(tw.x, 0.0) && almost_equal(tw.omega, 0.0)) {
    return;
  }
    // Check if new theta is zero
  if (almost_equal(tw.omega, 0.0)) {
    zero_angle = true;
  }

    // Create linear A matrix
  arma::mat A_mat = arma::eye(state_size_, state_size_);
  if (zero_angle) {
    A_mat(0, 2) = -tw.x * std::cos(robot_state_[2]);
    A_mat(1, 2) = tw.x * std::sin(robot_state_[2]);
    robot_state_[0] += tw.x * std::cos(robot_state_[2]);
    robot_state_[1] += tw.x * std::sin(robot_state_[2]);
  } else {
    // CITATION [12]
    auto theta_new = robot_state_[2] + tw.omega;
    auto Rad = tw.x / tw.omega;
    A_mat(0, 2) = Rad * (std::cos(theta_new) - std::cos(robot_state_[2]));
    A_mat(1, 2) = Rad * (std::sin(theta_new) - std::sin(robot_state_[2]));
    // End Citation
    robot_state_[0] += Rad * (std::sin(theta_new) - std::sin(robot_state_[2]));
    robot_state_[1] += Rad * (-std::cos(theta_new) + std::cos(robot_state_[2]));
    robot_state_[2] += tw.omega;
    robot_state_[2] = turtlelib::normalize_angle(robot_state_[2]);
  }

  // Update the covariance matrix
  P_mat_ = A_mat * P_mat_ * A_mat.t() + Q_;
}

void EKF::correct(int id, double r, double phi)
{
  int lx_idx, ly_idx;

  if (id_to_index_.count(id) == 0) {
    if (id_to_index_.size() >= (size_t)num_obs_) {
      std::cerr << "Warning: too many landmarks, ignoring ID " << id << "\n";
      return;
    }
    int index = id_to_index_.size();
    id_to_index_[id] = index;
    lx_idx = 3 + 2 * index;
    ly_idx = lx_idx + 1;

    // Initialize landmark position
    robot_state_[lx_idx] = robot_state_[0] + r * std::cos(phi + robot_state_[2]);
    robot_state_[ly_idx] = robot_state_[1] + r * std::sin(phi + robot_state_[2]);
  } else {
    int index = id_to_index_[id];
    lx_idx = 3 + 2 * index;
    ly_idx = lx_idx + 1;
  }
    // Construct the H matrix, map state space to measurement space
  arma::mat H_mat (2, state_size_, arma::fill::zeros);

  // Compute distance to each landmark
  auto dx = robot_state_[lx_idx] - robot_state_[0];
  auto dy = robot_state_[ly_idx] - robot_state_[1];
  auto dist_squared = dx * dx + dy * dy;
  auto dist = sqrt(dist_squared);
  arma::vec z = {r, phi};
  arma::vec z_hat = {dist, atan2(dy, dx) - robot_state_[2]};
  // CITATION [14]
  H_mat(0, 0) = -dx / dist;
  H_mat(0, 1) = -dy / dist;
  H_mat(0, 2) = 0.0;
  H_mat(1, 0) = dy / dist_squared;
  H_mat(1, 1) = -dx / dist_squared;
  H_mat(1, 2) = -1.0;

  // Landmark columns
  H_mat(0, lx_idx) = dx / dist;
  H_mat(0, ly_idx) = dy / dist;
  H_mat(1, lx_idx) = -dy / dist_squared;
  H_mat(1, ly_idx) = dx / dist_squared;
  // END CITATION

  // Compute Kalman Gain
  // arma::mat K_gain {3, 2, arma::fill::zeros}; // Kalman gain
  /// \todo This is too computationally expensive, switch this out for a class
  /// That only calculates the sections of the matrix that are non zero
  arma::mat K_gain = P_mat_ * H_mat.t() * (H_mat * P_mat_ * H_mat.t() + R_).i();   // Kalman gain

  arma::vec innovation = z - z_hat;
  innovation[1] = turtlelib::normalize_angle(innovation[1]);
  robot_state_ += K_gain * innovation;
  robot_state_[2] = turtlelib::normalize_angle(robot_state_[2]);

  // CITATION [15]
  arma::mat I = arma::eye(state_size_, state_size_);
  arma::mat IKH = I - K_gain * H_mat;
  P_mat_ = IKH * P_mat_ * IKH.t() + K_gain * R_ * K_gain.t();
  // END CITATION
}

void EKF::correct_unknown(double r, double phi)
{
  std::ofstream log("/tmp/ekf_debug.txt", std::ios::app);
  if (id_to_index_.size() >= (size_t)num_obs_) {
      return;
  }
  int lx_idx, ly_idx, index;
  auto min_dist = threshold;

  index = id_to_index_.size();
  log << "index" << index << "\n";
  lx_idx = 3 + 2 * index;
  ly_idx = lx_idx + 1;
  int best_k = lx_idx;

  // Construct the H matrix, linearized measurement model
  arma::mat H_mat (2, state_size_, arma::fill::zeros);
  // Add temporary landmark
  robot_state_[lx_idx] = robot_state_[0] + r * std::cos(phi + robot_state_[2]);
  robot_state_[ly_idx] = robot_state_[1] + r * std::sin(phi + robot_state_[2]);

  // Locate the closest landmark in the state vector
  for (size_t k = 3; k < (size_t)lx_idx; k+=2)
  {
    H_mat.zeros();
    auto dx = robot_state_[k] - robot_state_[0];
    auto dy = robot_state_[k+1] - robot_state_[1];
    auto dist_squared = dx * dx + dy * dy;
    auto dist = sqrt(dist_squared);
    arma::vec z = {r, phi};
    arma::vec z_hat = {dist, atan2(dy, dx) - robot_state_[2]};

    H_mat(0, 0) = -dx / dist;
    H_mat(0, 1) = -dy / dist;
    H_mat(0, 2) = 0.0;
    H_mat(1, 0) = dy / dist_squared;
    H_mat(1, 1) = -dx / dist_squared;
    H_mat(1, 2) = -1.0;

    // Landmark columns
    H_mat(0, k) = dx / dist;
    H_mat(0, k+1) = dy / dist;
    H_mat(1, k) = -dy / dist_squared;
    H_mat(1, k+1) = dx / dist_squared;

    // Compute the covariance
    auto psi = H_mat * P_mat_ * H_mat.t() + R_;

    // Compute expected measurement
    arma::vec innovation = z - z_hat;
    innovation[1] = turtlelib::normalize_angle(innovation[1]);

    // Compute Mahalonobis distance
    auto M_dist = as_scalar(innovation.t() * psi.i() * innovation);

    // Check if landmark distance with within Mahalonobic distance threshold
    log << "k=" << k << " M_dist=" << M_dist << " threshold=" << threshold << "\n";
    if (M_dist < min_dist)
    {
      min_dist = M_dist;

      best_k = k;
    }
  }

  // Check if the smallest distance threshold is the new landmark
  if (best_k == lx_idx)
  {
    // Only add if it has been seen consistently
    landmark_counts_[index]++;
    if (landmark_counts_[index] >= 5)
    {
      // Add new landmark to the map
      id_to_index_[index] = index;
      log << "Getting new landmark" << "\n";
      log.close();
      landmark_counts_.erase(index);
    }
  }
  // Run standard correct step
  // Compute distance to each landmark
  auto dx = robot_state_[best_k] - robot_state_[0];
  auto dy = robot_state_[best_k + 1] - robot_state_[1];
  auto dist_squared = dx * dx + dy * dy;
  auto dist = sqrt(dist_squared);
  arma::vec z = {r, phi};
  arma::vec z_hat = {dist, atan2(dy, dx) - robot_state_[2]};

  H_mat.zeros();

  H_mat(0, 0) = -dx / dist;
  H_mat(0, 1) = -dy / dist;
  H_mat(0, 2) = 0.0;
  H_mat(1, 0) = dy / dist_squared;
  H_mat(1, 1) = -dx / dist_squared;
  H_mat(1, 2) = -1.0;

  // Landmark columns
  H_mat(0, best_k) = dx / dist;
  H_mat(0, best_k + 1) = dy / dist;
  H_mat(1, best_k) = -dy / dist_squared;
  H_mat(1, best_k + 1) = dx / dist_squared;

  // Compute Kalman Gain
  arma::mat K_gain = P_mat_ * H_mat.t() * (H_mat * P_mat_ * H_mat.t() + R_).i();   // Kalman gain
  arma::vec innovation = z - z_hat;
  innovation[1] = turtlelib::normalize_angle(innovation[1]);
  robot_state_ += K_gain * innovation;
  robot_state_[2] = turtlelib::normalize_angle(robot_state_[2]);

  arma::mat I = arma::eye(state_size_, state_size_);
  arma::mat IKH = I - K_gain * H_mat;
  P_mat_ = IKH * P_mat_ * IKH.t() + K_gain * R_ * K_gain.t();
}

arma::vec EKF::return_pose()
{
  return robot_state_;
}

std::vector<double> EKF::landmark_pos(const int j)
{
  // j is the landmark number, so if j == 1, returns the 3rd and 4th slice of the robot_state vector
  return {robot_state_[1 + 2 * j], robot_state_[1 + (2 * j + 1)]};
}
