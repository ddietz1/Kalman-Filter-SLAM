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
find_package(std_srvs REQUIRED)

# Executable
add_executable(turtle_control src/turtle_control.cpp)

# Link dependencies
target_link_libraries(turtle_control PUBLIC
        ${geometry_msgs_TARGETS}
        ${nuturtlebot_msgs_TARGETS}
        ${sensor_msgs_TARGETS}
        rclcpp::rclcpp
        sensor_msgs::sensor_msgs_library
        turtlelib::turtlelib
)
# Include directories
target_include_directories(turtle_control PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

# Install
install(TARGETS turtle_control
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
        DESTINATION share/${PROJECT_NAME})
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
endif()

include(CTest)
if(Build_TESTING)
    find_package(Catch2 3 REQUIRED)

    add_executable(
        turtle_control_tests
        tests/test_turtle_control.cpp
    )

    target_link_libraries(
        turtle_control_tests
        turtle_control
        Catch2:Catch2WithMain
    )
    add_test(NAME turtle_control_tests COMMAND turtle_control_tests)
endif()