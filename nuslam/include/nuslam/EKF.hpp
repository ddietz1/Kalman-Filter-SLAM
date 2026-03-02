#include <armadillo>
#include <string>
#include <vector>
#include "diff_drive.hpp"
#include "geometry2d.hpp"
#include "angle.hpp"

using turtlelib::Twist2D;
using turtlelib::Transform2D;
struct state
{
    arma::vec x;
    arma::mat P;
    arma::mat Q;
    arma::mat R;
};

class EKF {
public:
    EKF(const Transform2D T, int state_size_, double Q_val, double R_val, int num_obs);

    void predict(const Twist2D tw);

    void correct(int id, double r, double phi);

    arma::vec return_pose();
private:
    int state_size_;
    double Q_val;
    double R_val;
    arma::vec robot_state_;
    arma::mat P_mat_;
    arma::mat Q_;
    arma::mat R_;
    std::unordered_map<int,bool> landmark_seen_;
    std::unordered_map<int, int> id_to_index_;
    int num_obs_;
};