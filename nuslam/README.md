### NUSLAM package
This package runs state estimation for a turtlebot3 in a simulated arena in Rviz using an Extended Kalman Filter.
# Running SLAM for known data association
The nuslam package contains a launch file that will launch rviz, the nusim launch file, a teleop_twist_keyboard for moving the robots, launchfiles to visualize blue and green turtlebot3s(to visualize odometry and the estimated state from SLAM respectively), and the odometry, turtle_control, and slam ROS2 nodes. Significant remappings are coded into the launch file, these will need to be updated if running this package using a custom odometry node.

Start the launch file:
```bash
run ros2 launch nuslam slam.launch.xml robot:=nusim
```
As you can see below, the behavior of the SLAM estimation is very dependent on the noise values present in the system. Below are two scenarios, the first has minimal noise inputs for the LIDAR, slip, and has a max range of 3.5 meters for the LIDAR. In the second I place the obstacles closer together, reduce the max range to 1 meter, and add significantly more slip, LIDAR, and input noise.
# Example run with minimal noise input.
<img width="1257" height="880" alt="556864741-00c75f60-cc3d-421b-bf1a-63b0a37cfb6a" src="https://github.com/user-attachments/assets/93637b95-3dc5-4d97-b7ad-6a0f1c6152c4" />

# Example run with more noise input.
<img width="1262" height="874" alt="Screenshot from 2026-03-03 14-03-59" src="https://github.com/user-attachments/assets/a858299d-9099-4fed-877d-0d16962ada3b" />
<img width="1260" height="883" alt="Screenshot from 2026-03-20 00-18-36" src="https://github.com/user-attachments/assets/01ff965f-b20e-4544-9138-15dbbf19ecb3" />

# Running SLAM for unknown data association
For unknown data association, a different launch file is used that uses a circle fitting algorithm to identify landmarks in the environment.
Start the launch file:
```bash
ros2 launch nuslam unknown_data_assoc.launch.xml
```
## Full run in simulation with unknown data association
<img width="1260" height="883" alt="Screenshot from 2026-03-20 00-18-36" src="https://github.com/user-attachments/assets/b93508f8-86b8-45ea-99cd-4a44951aed7a" />

## Pose Error

The robot was driven in a closed loop and returned near its starting position.
Final pose error was measured by comparing `red/base_footprint` (ground truth)
against the odometry and SLAM estimates.

| Metric                  | Odometry (blue) | SLAM (green) |
|-------------------------|-----------------|--------------|
| Translation error (m)   | 0.119           | 0.008        |
| Heading error (rad)     | 0.069           | 0.001        |
| Heading error (degrees) | 3.95°           | 0.07°        |

The EKF SLAM estimate reduced translation error by **93%** and heading error
by **99%** compared to odometry alone, demonstrating effective drift correction
through landmark-based state estimation.
