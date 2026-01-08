# Nuturtle  Description
URDF files for Nuturtle Robot
* `ros2 launch nuturtle_description load_one.launch.xml` to see the robot in rviz.
* `ros2 launch nuturtle_description load_all.launch.xml` to see four copies of the robot in rviz.
![](images/rviz.png)
* The rqt_graph when all four robots are visualized (Nodes Only, Hide Debug) is:
![](images/rqt_graph.svg)

# Launch File Details
* `ros2 launch nuturtle_description load_one.launch.xml -s`
  `Arguments (pass arguments as '<name>:=<value>'):

    'use_rviz':
        launch Rviz2 to visualize robot
        (default: 'true')

    'use_jsp':
        publish default joint states of the robot
        (default: 'true')

    'robot_description_file':
        no description given
        (default: FindPackageShare(pkg='nuturtle_description') + '/urdf/turtlebot3_burger.urdf.xacro')

    'color':
        One of: ['purple', 'green', 'blue', 'red']
        (default: 'purple')

    'rviz_config':
        no description given
        (default: FindPackageShare(pkg='nuturtle_description') + '/config/' + LaunchConfig('color') + 'load_one.rviz')`
* `ros2 launch nuturtle_description load_all.launch.xml -s`
  `Arguments (pass arguments as '<name>:=<value>'):

    'use_rviz':
        launch Rviz2 to visualize robot
        (default: 'true')

    'use_jsp':
        publish default joint states of the robot
        (default: 'true')

    'robot_description_file':
        no description given
        (default: FindPackageShare(pkg='nuturtle_description') + '/urdf/turtlebot3_burger.urdf.xacro')

    'color':
        One of: ['purple', 'green', 'blue', 'red']
        (default: 'purple')

    'rviz_config':
        no description given
        (default: FindPackageShare(pkg='nuturtle_description') + '/config/' + LaunchConfig('color') + 'load_one.rviz')`