# ME495 Sensing, Navigation and Machine Learning For Robotics
* Derek Dietz
* Winter 2025
# Package List
This repository consists of several ROS packages
- <nuturtle_description> - Specifies the turtlebot3 xacro files and rviz configuration for viewing mutliple bots in a single arena.
- <turtlelib> - Package with multiple classes for allowing Transform, Vector, Point, and Twist object arithmetic.
- <nusim> - A simulator for adding obstacles and walls to the rviz arena within a ROS node which also creates multiple publishers and a reset service.
- <nuturtle_control> = Package containing ROS nodes for Odometry, robot control, and specific commands such as making the robot move in a circle or via teleop.
- <nuslam> - Package for running an Extended Kalman Filter on the turtlebot3 for robot state estimation.

# DEMO VIDEOS
## TurtleBot Driving
https://private-user-images.githubusercontent.com/107367597/546992272-88b9b63d-8e34-403e-ac9a-281c74fcaded.mp4?jwt=eyJ0eXAiOiJKV1QiLCJhbGciOiJIUzI1NiJ9.eyJpc3MiOiJnaXRodWIuY29tIiwiYXVkIjoicmF3LmdpdGh1YnVzZXJjb250ZW50LmNvbSIsImtleSI6ImtleTUiLCJleHAiOjE3NzA2Mjc3MzMsIm5iZiI6MTc3MDYyNzQzMywicGF0aCI6Ii8xMDczNjc1OTcvNTQ2OTkyMjcyLTg4YjliNjNkLThlMzQtNDAzZS1hYzlhLTI4MWM3NGZjYWRlZC5tcDQ_WC1BbXotQWxnb3JpdGhtPUFXUzQtSE1BQy1TSEEyNTYmWC1BbXotQ3JlZGVudGlhbD1BS0lBVkNPRFlMU0E1M1BRSzRaQSUyRjIwMjYwMjA5JTJGdXMtZWFzdC0xJTJGczMlMkZhd3M0X3JlcXVlc3QmWC1BbXotRGF0ZT0yMDI2MDIwOVQwODU3MTNaJlgtQW16LUV4cGlyZXM9MzAwJlgtQW16LVNpZ25hdHVyZT00ZjBmM2IxODYxZTM1ZGYyMGY3MGQyN2NiMzQzZTM5OWI2NTNkYmQzMjY1MWNkMGQxMjE3MWM2ZmM5ODAzNDAwJlgtQW16LVNpZ25lZEhlYWRlcnM9aG9zdCJ9.GCWQS1hsusx8Jw-dexZiTYXbugxJihUEK93SpvoFZew

## Turtlebot Driving Simulation
https://private-user-images.githubusercontent.com/107367597/546992131-274ce723-63c9-45a2-945a-19d323abb639.mp4?jwt=eyJ0eXAiOiJKV1QiLCJhbGciOiJIUzI1NiJ9.eyJpc3MiOiJnaXRodWIuY29tIiwiYXVkIjoicmF3LmdpdGh1YnVzZXJjb250ZW50LmNvbSIsImtleSI6ImtleTUiLCJleHAiOjE3NzA2Mjc3OTUsIm5iZiI6MTc3MDYyNzQ5NSwicGF0aCI6Ii8xMDczNjc1OTcvNTQ2OTkyMTMxLTI3NGNlNzIzLTYzYzktNDVhMi05NDVhLTE5ZDMyM2FiYjYzOS5tcDQ_WC1BbXotQWxnb3JpdGhtPUFXUzQtSE1BQy1TSEEyNTYmWC1BbXotQ3JlZGVudGlhbD1BS0lBVkNPRFlMU0E1M1BRSzRaQSUyRjIwMjYwMjA5JTJGdXMtZWFzdC0xJTJGczMlMkZhd3M0X3JlcXVlc3QmWC1BbXotRGF0ZT0yMDI2MDIwOVQwODU4MTVaJlgtQW16LUV4cGlyZXM9MzAwJlgtQW16LVNpZ25hdHVyZT0zZTdkODhhMThhNThiNjRhZmZkNDhkZTgxMWE0MzdiMDYzZWYzYWU4YmFiZmY3YmVhY2VjMGZkMWEzMDU5NjU4JlgtQW16LVNpZ25lZEhlYWRlcnM9aG9zdCJ9.tEr1M7rPtvg7_8GTZdAtZIOagLRV5WvAopuezxetguo
## EKF SLAM IN SIMULATION
https://github.com/user-attachments/assets/1d6d12a1-4064-46ed-a451-870565ec692e
## EKF SLAM IN REAL WORLD


After the conclusion of these tests the total odometry error was recorded as:
position:
      x: 0.22781
      y: -0.21522
      z: 0.0
    orientation:
      x: -0.0
      y: 0.0
      z: 0.54456
      w: -0.63993
