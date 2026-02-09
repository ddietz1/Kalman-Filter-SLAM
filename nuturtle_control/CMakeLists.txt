cmake_minimum_required(VERSION 3.20)
project(nuturtle_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nuturtlebot_msgs REQUIRED)
find_package(turtlelib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nuturtle_control_interfaces REQUIRED)

add_executable(turtle_control src/turtle_control.cpp)
add_executable(odometry src/odometry.cpp)
add_executable(circle src/circle.cpp)

target_link_libraries(
  turtle_control PUBLIC rclcpp::rclcpp ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${tf2_TARGETS}
  ${tf2_ros_TARGETS}
  ${tf2_geometry_msgs_TARGETS}
  ${nuturtlebot_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${nuturtle_control_interfaces_TARGETS}
  turtlelib::turtlelib
)
# ament_target_dependencies(turtle_control
#   rclcpp
#   std_msgs
#   std_srvs
#   sensor_msgs
#   geometry_msgs
#   tf2
#   tf2_ros
#   tf2_geometry_msgs
#   nuturtlebot_msgs
#   nav_msgs
#   nuturtle_control_interfaces
# )
target_link_libraries(
  odometry PUBLIC rclcpp::rclcpp ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${tf2_TARGETS}
  ${tf2_ros_TARGETS}
  ${nuturtlebot_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${nuturtle_control_interfaces_TARGETS}
  turtlelib::turtlelib
)
# ament_target_dependencies(odometry
#   rclcpp
#   std_msgs
#   std_srvs
#   geometry_msgs
#   sensor_msgs
#   tf2
#   tf2_ros
#   nuturtlebot_msgs
#   nav_msgs
#   nuturtle_control_interfaces
# )

target_link_libraries(
  circle PUBLIC rclcpp::rclcpp ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${tf2_ros_TARGETS}
  ${tf2_geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${nuturtle_control_interfaces_TARGETS}
  turtlelib::turtlelib
)
# ament_target_dependencies(circle
#   rclcpp
#   std_msgs
#   std_srvs
#   geometry_msgs
#   sensor_msgs
#   tf2_ros
#   nav_msgs
#   nuturtle_control_interfaces
# )

# target_link_libraries(turtle_control
#   turtlelib::turtlelib
# )

# target_link_libraries(odometry
#   turtlelib::turtlelib
# )

# target_link_libraries(circle
#   turtlelib::turtlelib
# )

# Include directories
target_include_directories(turtle_control PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

# Install
install(TARGETS turtle_control odometry circle
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
        DESTINATION share/${PROJECT_NAME})

        # Allow generation of doxygen documentation
find_package(Doxygen)
# Building documentation should be optional.
# To build documentation pass -DBUILD_DOCS=ON when generating the build system
option(BUILD_DOCS "Build the documentation" OFF)

# build the documentation
if(${DOXYGEN_FOUND} AND ${BUILD_DOCS})
    # Turn the README.md into the homepage of the doxygen docs
    set(DOXYGEN_USE_MDFILE_AS_MAINPAGE README.md)

    # Tell Doxygen where to find the documentation
    doxygen_add_docs(doxygen include/ src/ README.md ALL)

    # The documentation will be in the build/html directory
    # The main page is build/html/index.html
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  include(CTest)

  find_package(Catch2 3 REQUIRED)
  find_package(catch_ros2 REQUIRED)

  add_executable(turtle_control_test
      test/turtle_control_test.cpp
  )

  add_executable(turtle_odom_test_node
      test/turtle_odom_test_node.cpp
  )

  target_link_libraries(
    turtle_control_test
    rclcpp::rclcpp
    ${std_srvs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nuturtlebot_msgs_TARGETS}
    ${tf2_TARGETS}
    ${tf2_ros_TARGETS}
    ${sensor_msgs_TARGETS}
    turtlelib::turtlelib
    catch_ros2::catch_ros2_with_node_main
  )

  target_link_libraries(
    turtle_odom_test_node
    rclcpp::rclcpp
    ${std_srvs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nuturtlebot_msgs_TARGETS}
    ${tf2_TARGETS}
    ${tf2_ros_TARGETS}
    ${sensor_msgs_TARGETS}
    ${nuturtle_control_interfaces_TARGETS}
    turtlelib::turtlelib
    catch_ros2::catch_ros2_with_node_main
  )

  # target_link_libraries(turtle_control_test
  #     turtlelib::turtlelib
  #     catch_ros2::catch_ros2_with_node_main
  # )

  # target_link_libraries(turtle_odom_test_node
  #     turtlelib::turtlelib
  #     catch_ros2::catch_ros2_with_node_main
  # ) 


  # ament_target_dependencies(
  #   turtle_control_test
  #   rclcpp
  #   std_srvs
  #   geometry_msgs
  #   nuturtlebot_msgs
  #   sensor_msgs
  #   tf2
  #   tf2_ros
  # )

  # ament_target_dependencies(
  #   turtle_odom_test_node
  #   rclcpp
  #   std_srvs
  #   geometry_msgs
  #   sensor_msgs
  #   tf2
  #   tf2_ros
  #   nav_msgs
  #   nuturtle_control_interfaces
  # )


  install(
    TARGETS turtle_control_test turtle_odom_test_node
    DESTINATION lib/${PROJECT_NAME}
  )

  install(FILES
    test/turtle_control_test.launch.xml
    test/turtle_odom_test.launch.xml
    test/turtle_circle_test.launch.xml
    DESTINATION share/${PROJECT_NAME}
  )

  catch_ros2_add_integration_test(turtle_control_test
  LAUNCH_FILE turtle_control_test.launch.xml
  )

  catch_ros2_add_integration_test(turtle_odom_test_node
  LAUNCH_FILE turtle_odom_test.launch.xml
  )

endif()
ament_package()