# ME495 Sensing, Navigation and Machine Learning For Robotics
* Derek Dietz
* Winter 2025

This package creates several launch files for starting a simulation in Rviz using the turtlebot3 descriptions from nuturtle_description.

The launchfiles provided are as follows:

* nusim.launch.xml - This launch file starts an rviz configuration to visualize the turtlebots as well as arena walls and several cylindrical obstacles which can be configured by the user with a yaml file. The parameters that can be configured via yaml are the length and width of the arena walls as well as the x,y coordinates and number of the cylindrical obstacles. The user can also state where the red turtlebot should start in the area in x,y coordinates.