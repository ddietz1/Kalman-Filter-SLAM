// Refer to doc/kinematics for derivations
#include "diff_drive.hpp"
#include <istream>
#include <ostream>
#include <cmath>
#include <vector>
#include <array>
#include <numbers>

using namespace turtlelib;

// Define constants
/// \todo These need to be changed based on the yaml
double start_x = 0.0;
double start_y = 0.0;
double start_theta = 0.0;

// Kinematics derivation
Transform2D T_body({start_x, start_y}, start_theta);

/// \todo Calculate transforms and adjoints between frames
// Transform2D T_br({0.0, wheel_dist_ / 2});
// Transform2D T_bl({0.0, -wheel_dist_ / 2});
/// \todo calculate body frame twist in each wheel frame

/// \todo Relate body frame to wheel frame twists

WheelCoord turtlelib::DiffDrive::track_wheel_pos() const
{
    return {phi_.right, phi_.left};
}

Transform2D turtlelib::DiffDrive::track_bot_config() const
{
    return configuration_;
}

void turtlelib::DiffDrive::update_config(const WheelCoord new_phi)
{
    // updates the robot configuration and returns the new twist

    // Declare constants
    double x_dot_b;  // Velocities in body frame
    double y_dot_b;

    // Grab current wheel position
    WheelCoord current_phi = track_wheel_pos();

    // Grab current robot pose
    Transform2D current_pose = track_bot_config();
    Vector2D current_trans = current_pose.translation();

    double theta = current_pose.rotation();
    double delta_phir = new_phi.right - current_phi.right;  // This is in one unit time so this is the derivative
    double delta_phil = new_phi.left - current_phi.left;

    // Convert to arc length based on wheel radius
    double arc_right = delta_phir * wheel_rad_;
    double arc_left = delta_phil * wheel_rad_;

    // Compute distance
    // EQUATION [4]
    double Vb = (arc_right + arc_left)/2;
    // EQUATION [3]
    double omega = (arc_right - arc_left)/wheel_dist_;

    // Determine if the path is straight or circular
    if (std::abs(omega) < 1e-6) {
        x_dot_b = Vb;
        y_dot_b = 0.0;
    }
    else {
        // Citation Chat GPT 
        double R = Vb / omega;
        x_dot_b = R * std::sin(omega);
        y_dot_b = R * (1 - std::cos(omega));
    }

    double x_dot = std::cos(theta) * x_dot_b - std::sin(theta) * y_dot_b;
    double y_dot = std::sin(theta) * x_dot_b + std::cos(theta) * y_dot_b;
    // End Citation

    // Compute new Pose
    double new_x = current_trans.x + x_dot;
    double new_y = current_trans.y + y_dot;
    double new_theta = theta + omega;

    // Store the new configuration
    configuration_ = Transform2D({new_x, new_y}, std::atan2(std::sin(new_theta), std::cos(new_theta)));
    phi_ = new_phi;
}

Wheel_vel turtlelib::DiffDrive::compute_wheel_velocity(const Twist2D tw_b) // this doesn't modify the object, it should be a const function
{
    // don't leave commented out code in the final version, particularly without a comment explaining why it's commented out
    // // Calculate twist in the wheel frames, apply adjoint
    // Twist2D tw_wr;  // Right wheel
    // tw_wr.omega = tw_b.omega;
    // tw_wr.x = tw_b.x + (wheel_dist_ / 2) * tw_b.omega;
    // tw_wr.y = tw_b.y;

    // Twist2D tw_wl;  // Left wheel
    // tw_wl.omega = tw_b.omega;
    // tw_wl.x = tw_b.x - (wheel_dist_ / 2) * tw_b.omega;
    // tw_wl.y = tw_b.y;
    if (tw_b.y > 1e-6)
    {throw std::invalid_argument("No wheel velocities can satisfy this twist without slipping");}

    // Solve for angular velocity of each wheel
    // No y component due to no slipping constraint
    // EQUATION [1]
    double phi_dot_r = ((wheel_dist_ / 2) * tw_b.omega + tw_b.x) / wheel_rad_; // use 2.0 instead of 2
    double phi_dot_l = ((-wheel_dist_ / 2) * tw_b.omega + tw_b.x) / wheel_rad_;

    return {phi_dot_r, phi_dot_l};
}

// does not modify anything, should be const
Twist2D turtlelib::DiffDrive::compute_body_twist(const WheelCoord new_phi)
{
    // Calculate body twist given new wheel angles

    // Grab old wheel positons
    WheelCoord phi = track_wheel_pos();

    // Compute velocity
    // EQUATION [2]
    double dphi_r = wheel_rad_ * (new_phi.right - phi.right);
    double dphi_l = wheel_rad_ * (new_phi.left - phi.left);

    Twist2D body_tw;
    // EQUATION [3]
    body_tw.omega = (dphi_r - dphi_l) / wheel_dist_;
    // EQUATION [4]
    body_tw.x = 0.5 * (dphi_r + dphi_l);
    body_tw.y = 0.0;
    return body_tw;
}   

void turtlelib::DiffDrive::force_config(const Transform2D config)
{
    configuration_ = config;
}

// constructors shoudl be delegated. one constructor can call another
turtlelib::DiffDrive::DiffDrive(WheelCoord wheels, Transform2D configuration, double wheel_rad_, double wheel_dist_)
: phi_{wheels}, configuration_{configuration}, wheel_rad_{wheel_rad_}, wheel_dist_{wheel_dist_} {}

turtlelib::DiffDrive::DiffDrive(double wheel_rad_, double wheel_dist_) :
phi_(), configuration_(), wheel_rad_{wheel_rad_}, wheel_dist_{wheel_dist_} {}
