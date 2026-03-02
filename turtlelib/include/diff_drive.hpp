/// \file 
/// \brief Kinematics of a differential drive robot
#pragma once
#include<iosfwd>
#include"geometry2d.hpp"
#include"se2d.hpp"
#include<format>
#include<istream>

namespace turtlelib
{
    struct WheelCoord
    {
        /// \brief the rotation angle of the right wheel
        double right = 0.0;

        /// \brief the rotation angle of the left wheel
        double left = 0.0;
    };

    struct Wheel_vel
    {
        /// \brief the velocity of the right wheel
        double right_vel = 0.0;

        /// \brief the velocity of the left wheel
        double left_vel = 0.0;
    };

    /// \brief Differential drive class
    class DiffDrive
    {
    public:
        /// \brief constructor for a Diff Drive class object
        /// \param wheel_rad_ Radius of the wheels
        /// \param wheel_dist_ Distance between each wheel center
        DiffDrive(double wheel_rad_, double wheel_dist_);

        /// \brief constructor for a Diff Drive class object
        /// \param wheels Initial rotation angle of each wheel
        /// \param configuration Initial config(Transform2D) of the robot
        /// \param wheel_rad_ Radius of the wheels
        /// \param wheel_dist_ Distance between each wheel center
        DiffDrive(WheelCoord wheels, Transform2D configuration, double wheel_rad_, double wheel_dist_);
        /// \brief Track the position(phi_r, phi_l) of each wheel
        /// \returns WheelCoord object
        WheelCoord track_wheel_pos() const;

        /// \brief Track the configuration(q = (x, y, theta)) of the robot
        /// \returns BotConfig object
        Transform2D track_bot_config() const;

        /// \brief Force the bot to reset to a requested config
        /// \param config Configuration for the bot to be reset
        void force_config(const Transform2D config);

        // Forward Kinematrics functions
        /// \brief Update the robot pose given new wheel positions
        void update_config(const WheelCoord new_phi);

        // Inverse Kinematics functions
        /// \brief Compute wheel velocities required to make to make the robot move with a given body twist
        Wheel_vel compute_wheel_velocity(const Twist2D tw_b);

        // Helper function for computing twist based on new wheel pos
        Twist2D compute_body_twist(const WheelCoord new_phi);


    private:
        WheelCoord phi_;
        Transform2D configuration_;
        double wheel_rad_;
        double wheel_dist_;
    };
}