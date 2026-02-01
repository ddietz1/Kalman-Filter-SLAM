# ME495 Sensing, Navigation and Machine Learning For Robotics
* Derek Dietz
* Winter 2025

The following is a brief description of the three header files included in this library

* geometry2d.hpp
This file impliments a struct for creating a 2D point as well as a 2D vector. The file also declares functions for common arithmetic operators for the points and vectors including addition, subtraction, and multiplication. Operators for processing input and output streams into points and vectors are included as well. Finally formatters are included for points and vectors

* se2d.hpp
This file impliments a struct for creating a 2D twist object as well as a class for constucting and operating on 2D rigid body transformations. Common constructors for creating transforms with pure rotation, translation, and the ID transform are included, as well as operators for multiplying and finding the inverse of a transformation matrix. A formatter for a transform is also added.

* svg.hpp
This file declares a class called Svg with functions used to create an svg file and draw the points, vectors, and transforms from the previous two files as an svg file.

* diff_drive.hpp
This file declares a class called diff_drive with functions used to calculate the twists necessary to achieve certain robot configurations, compute body configurations with a given body twist, and functions to retrive the current wheel rotation angles and robot configuration.