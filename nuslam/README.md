### NUSLAM package
This package runs state estimation for a turtlebot3 in a simulated arena in Rviz using an Extended Kalman Filter.
# Running SLAM
The nuslam package contains a launch file that will launch rviz, the nusim launch file, a teleop_twist_keyboard for moving the robots, launchfiles to visualize blue and green turtlebot3s(to visualize odometry and the estimated state from SLAM respectively), and the odometry, turtle_control, and slam ROS2 nodes. Significant remappings are coded into the launch file, these will need to be updated if running this package using a custom odometry node.

Start the launch file:
```bash
run ros2 launch nuslam slam.launch.xml robot:=nusim
```

# Example run using generated LIDAR data
[https://private-user-images.githubusercontent.com/107367597/556864741-00c75f60-cc3d-421b-bf1a-63b0a37cfb6a.png](https://private-user-images.githubusercontent.com/107367597/556864741-00c75f60-cc3d-421b-bf1a-63b0a37cfb6a.png?jwt=eyJ0eXAiOiJKV1QiLCJhbGciOiJIUzI1NiJ9.eyJpc3MiOiJnaXRodWIuY29tIiwiYXVkIjoicmF3LmdpdGh1YnVzZXJjb250ZW50LmNvbSIsImtleSI6ImtleTUiLCJleHAiOjE3NzI0NTMwNTAsIm5iZiI6MTc3MjQ1Mjc1MCwicGF0aCI6Ii8xMDczNjc1OTcvNTU2ODY0NzQxLTAwYzc1ZjYwLWNjM2QtNDIxYi1iZjFhLTYzYjBhMzdjZmI2YS5wbmc_WC1BbXotQWxnb3JpdGhtPUFXUzQtSE1BQy1TSEEyNTYmWC1BbXotQ3JlZGVudGlhbD1BS0lBVkNPRFlMU0E1M1BRSzRaQSUyRjIwMjYwMzAyJTJGdXMtZWFzdC0xJTJGczMlMkZhd3M0X3JlcXVlc3QmWC1BbXotRGF0ZT0yMDI2MDMwMlQxMTU5MTBaJlgtQW16LUV4cGlyZXM9MzAwJlgtQW16LVNpZ25hdHVyZT04YmRjZWFjOGUzNjEzNDYwNjAzNTFlOTBhMWQxYThlYzE3M2IwYzY4MjMwN2NkY2NhZDg5MGZmZjM3Yjc4OWMyJlgtQW16LVNpZ25lZEhlYWRlcnM9aG9zdCJ9.imcpomJL2nus5C7CvOLf9y0UlrJxDDye7Vl5USFM1YE)
