cmake_minimum_required(VERSION 3.20)
project(nuslam)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Armadillo REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(turtlelib REQUIRED)
find_package(nuturtlebot_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_executable(nuslam src/slam.cpp src/EKF.cpp)

add_executable(landmarks src/landmarks.cpp src/circle_algorithm.cpp)

# target_link_libraries(nuslam
#   ${ARMADILLO_LIBRARIES}
# )

target_link_libraries(
  nuslam PUBLIC rclcpp::rclcpp ${std_msgs_TARGETS}
  ${ARMADILLO_LIBRARIES}
  ${std_srvs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${tf2_TARGETS}
  ${tf2_ros_TARGETS}
  ${tf2_geometry_msgs_TARGETS}
  ${nuturtlebot_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  # Armadillo::Armadillo
  turtlelib::turtlelib
)

target_link_libraries(
  landmarks PUBLIC rclcpp::rclcpp ${std_msgs_TARGETS}
  ${ARMADILLO_LIBRARIES}
  ${std_srvs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${tf2_TARGETS}
  ${tf2_ros_TARGETS}
  ${tf2_geometry_msgs_TARGETS}
  ${nuturtlebot_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  turtlelib::turtlelib
)

target_include_directories(nuslam PUBLIC
  ${ARMADILLO_INCLUDE_DIRS}
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(landmarks PUBLIC
  ${ARMADILLO_INCLUDE_DIRS}
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(TARGETS nuslam DESTINATION lib/${PROJECT_NAME})
install(TARGETS landmarks DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY include
  DESTINATION share/${PROJECT_NAME}
)

# build the documentation
if(${DOXYGEN_FOUND} AND ${BUILD_DOCS})
    # Turn the README.md into the homepage of the doxygen docs
    set(DOXYGEN_USE_MDFILE_AS_MAINPAGE README.md)

    # Tell Doxygen where to find the documentation
    doxygen_add_docs(doxygen include/ src/ README.md ALL)

    # The documentation will be in the build/html directory
    # The main page is build/html/index.html
endif()

# Testing stuff
include(CTest)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(Catch2 3 REQUIRED)

  add_executable(nuslam_tests
            tests/circle_tests.cpp
            src/circle_algorithm.cpp
    )

  target_compile_features(nuslam_tests PUBLIC cxx_std_20)
  target_include_directories(nuslam_tests PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../turtlelib/include>
  ${ARMADILLO_INCLUDE_DIRS}
  )
  target_link_libraries(nuslam_tests
          turtlelib::turtlelib
          Catch2::Catch2WithMain
          ${ARMADILLO_LIBRARIES}
  )

  add_test(NAME nuslam_tests COMMAND nuslam_tests)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
