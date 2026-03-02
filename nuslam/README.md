### NUSLAM package
This package runs state estimation for a turtlebot3 in a simulated arena in Rviz using an Extended Kalman Filter.
# Running SLAM
The nuslam package contains a launch file that will launch rviz, the nusim launch file, a teleop_twist_keyboard for moving the robots, launchfiles to visualize blue and green turtlebot3s(to visualize odometry and the estimated state from SLAM respectively), and the odometry, turtle_control, and slam ROS2 nodes. Significant remappings are coded into the launch file, these will need to be updated if running this package using a custom odometry node.

Start the launch file:
```bash
run ros2 launch nuslam slam.launch.xml robot:=nusim
```

# Example run using generated LIDAR data
![SLAM debug screenshot]([https://github.com/ME495-Navigation/slam-ddietz1/issues/3#issue-4010812324](https://private-user-images.githubusercontent.com/107367597/556864741-00c75f60-cc3d-421b-bf1a-63b0a37cfb6a.png)
