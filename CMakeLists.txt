cmake_minimum_required(VERSION 3.20)

project(Pathfinder)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# No CGAL any more: the geometry is in helper.h
find_package(SFML 2.5 COMPONENTS graphics window system REQUIRED)

add_executable(Pathfinder
                Asterism.cpp
                Board.cpp
                Board_set.cpp
                Discrete_point.cpp
                State.cpp
                A_star.cpp
                Trajectory.cpp
                Motion_planner.cpp
                Simulation.cpp
                Animation.cpp
                main.cpp)

target_compile_definitions(Pathfinder PRIVATE PATHFINDER_ASSETS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets")

target_link_libraries(Pathfinder
                        sfml-graphics
                        sfml-window
                        sfml-system)

# Automatic tests (no graphics)
add_executable(Pathfinder_tests
                Asterism.cpp
                Board.cpp
                Board_set.cpp
                Discrete_point.cpp
                State.cpp
                A_star.cpp
                Trajectory.cpp
                Motion_planner.cpp
                Simulation.cpp
                tests.cpp)
target_compile_definitions(Pathfinder_tests PRIVATE PATHFINDER_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")
enable_testing()
add_test(NAME Pathfinder_tests COMMAND Pathfinder_tests)
