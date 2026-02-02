cmake_minimum_required(VERSION 3.20)
project(turtlelib)

# Switch to g++?
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Locate dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(turtlelib src/geometry2d.cpp src/se2d.cpp src/svg.cpp src/diff_drive.cpp)

target_include_directories(turtlelib
        PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/>
        $<INSTALL_INTERFACE:include/>)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

target_compile_features(turtlelib PUBLIC cxx_std_23)

add_executable(converter src/converter.cpp)
add_executable(frame_main src/frame_main.cpp)

target_include_directories(converter
        PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_include_directories(
        frame_main
        PUBLIC
        include
)

target_link_libraries(converter Eigen3::Eigen turtlelib)
target_link_libraries(frame_main turtlelib)

target_compile_features(converter PRIVATE cxx_std_23)

# target_link_libraries(Name Eigen3::Eigen libname)

install(DIRECTORY include/ DESTINATION include)

install(TARGETS turtlelib converter EXPORT turtlelib-targets)

install(TARGETS frame_main
    RUNTIME DESTINATION bin)

# Install CMake config
install(EXPORT turtlelib-targets
    FILE turtlelib-config.cmake
    NAMESPACE turtlelib::
    DESTINATION lib/cmake/${PROJECT_NAME})
# configure_file(turtlelib-config.cmake.in turtlelib-config.cmake @ONLY)
# install(FILES ${CMAKE_CURRENT_BINARY_DIR}/turtlelib-config.cmake
#         DESTINATION lib/cmake/${PROJECT_NAME})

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

# Testing stuff

include(CTest)
if(BUILD_TESTING)
    find_package(Catch2 3 REQUIRED)

    add_executable(turtlelib_tests
            tests/test_geometry2d.cpp
            tests/test_se2d.cpp
            tests/test_svg.cpp
            tests/test_diff_drive.cpp
    )

    target_link_libraries(turtlelib_tests
            turtlelib
            Catch2::Catch2WithMain
    )

    add_test(NAME turtlelib_tests COMMAND turtlelib_tests)

#    add_executable(test_se2d
#            test/test_se2d.cpp
#    )
#    target_link_libraries(test_se2d
#            turtlelib
#            Catch2::Catch2WithMain
#    )
#    add_test(NAME test_se2d COMMAND test_se2d)
endif()
