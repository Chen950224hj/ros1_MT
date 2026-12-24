cmake_minimum_required(VERSION 3.0.2)
project(planning)

SET(CMAKE_BUILD_TYPE Debug)
# SET(CMAKE_VERBOSE_MAKEFILE:BOOL=ON)
# set(CMAKE_CXX_FLAGS_DEBUG "-O0 -Wall -g -ggdb")
# set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall")
## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++17)
set(CMAKE_CXX_STANDARD 17)  # 或 17, 20
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# add_compile_options(-fsanitize=address -g)

#测试
# if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#     add_compile_options(-fsanitize=address -fno-omit-frame-pointer -g)
#     set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -fsanitize=address")
#     set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -fsanitize=address")
# endif()

set(SRC_FILE
planner/planner_src/Frenet/cartesian_frenet_conversion.cpp

planner/planner_src/Polynomial/QuinticPolynomial.cpp
planner/planner_src/Polynomial/QuarticPolynomial.cpp
planner/planner_src/Polynomial/quartic_polynomial_curve1d.cpp
planner/planner_src/Polynomial/quintic_polynomial_curve1d.cpp
planner/planner_src/Polynomial/polynomial_xd.cpp

planner/planner_src/Spline/CubicSpline1D.cpp
planner/planner_src/Spline/CubicSpline2D.cpp
planner/planner_src/Spline/spline_1d_constraint.cpp
planner/planner_src/Spline/spline_1d_kernel.cpp
planner/planner_src/Spline/spline_seg_kernel.cpp
planner/planner_src/Spline/spline_1d_seg.cpp
planner/planner_src/Spline/spline_1d_solver.cpp
planner/planner_src/Spline/spline_1d.cpp
 
planner/planner_src/Obstacle/Obstacle.cpp
planner/planner_src/Obstacle/Obstacle_test.cpp
planner/planner_src/Obstacle/Obstacle_avoid.cpp
planner/planner_src/Obstacle/boundarys.cpp
planner/planner_src/Obstacle/Ob_prediction_trajectory.cpp
planner/planner_src/Obstacle/math.cpp
planner/planner_src/Obstacle/path_detection.cpp

planner/planner_src/Lattice_planner/lattice_planner.cpp
planner/planner_src/Lattice_planner/trajectory_evaluator.cpp
planner/planner_src/Lattice_planner/piecewise_acceleration_trajectory1d.cpp
    planner/planner_src/Lattice_planner/lattice_trajectory1d.cpp
    planner/planner_src/Lattice_planner/trajectory_combiner.cpp
    planner/planner_src/Lattice_planner/trajectory1d_generator.cpp
    planner/planner_src/Lattice_planner/end_condition_sampler.cpp
    planner/planner_src/Lattice_planner/feasible_region.cpp
    planner/planner_src/Lattice_planner/path_time_graph.cpp
    planner/planner_src/Lattice_planner/collision_checker.cpp
    planner/planner_src/Lattice_planner/constraint_checker.cpp
    planner/planner_src/Lattice_planner/piecewise_braking_trajectory_generator.cpp
    planner/planner_src/Lattice_planner/prediction_querier.cpp
    planner/planner_src/Lattice_planner/PlanningTarget.cpp

    planner/planner_src/common/Config.cpp
    planner/planner_src/common/angle.cpp
    planner/planner_src/common/auxiliary_function.cpp
    planner/planner_src/common/box2d.cpp
    planner/planner_src/common/line_segment2d.cpp
    planner/planner_src/common/math_utils.cpp
    planner/planner_src/common/polygon2d.cpp
    planner/planner_src/common/sin_table.cpp
    planner/planner_src/common/vec2d.cpp
    planner/planner_src/common/speed_limit.cpp
    planner/planner_src/common/speed_data.cpp
    planner/planner_src/common/speed_limit_decider.cpp

    planner/planner_src/path/path_matcher.cpp
    planner/planner_src/path/path_data.cpp
    planner/planner_src/path/path_boundary.cpp
    planner/planner_src/path/path_bounds_decider.cpp
    planner/planner_src/path/path_matcher.cpp
    planner/planner_src/path/FrenetPath.cpp
    planner/planner_src/path/trajectoryPoint.cpp
    planner/planner_src/path/path_points.cpp

    planner/planner_src/ReferenceLine/reference_point.cpp
    planner/planner_src/ReferenceLine/reference_line.cpp
    planner/planner_src/ReferenceLine/reference_line_info.cpp
    planner/planner_src/ReferenceLine/ReferenceLine_Split.cpp

    planner/planner_src/QP/constant_jerk_trajectory1d.cpp
    planner/planner_src/QP/lateral_osqp_optimizer.cpp
    planner/planner_src/QP/lateral_qp_optimizer.cpp
    planner/planner_src/QP/piecewise_jerk_trajectory1d.cpp
    planner/planner_src/QP/piecewise_jerk_path_problem.cpp
    planner/planner_src/QP/piecewise_jerk_problem.cpp
    planner/planner_src/QP/piecewise_jerk_speed_problem.cpp
    planner/planner_src/QP/osqp_spline_1d_solver.cpp
    planner/planner_src/QP/piecewise_linear_constraint.cpp
    planner/planner_src/QP/piecewise_linear_generator.cpp
    planner/planner_src/QP/piecewise_linear_kernel.cpp
    planner/planner_src/QP/qp_solver.cpp
    planner/planner_src/QP/active_set_spline_1d_solver.cpp
    planner/planner_src/QP/active_set_qp_solver.cpp
    planner/planner_src/QP/affine_constraint.cpp
    planner/planner_src/QP/fem_pos_smoother.cpp
    planner/planner_src/QP/fem_pos_deviation_sqp_osqp_interface.cpp
    planner/planner_src/QP/fem_pos_deviation_osqp_interface.cpp
    ##planner/planner_src/Hybrid_a_star/bucketedqueue.cpp
    ##planner/planner_src/Hybrid_a_star/dynamicvoronoi.cpp
    ##planner/planner_src/Hybrid_a_star/grid_search.cpp
    ##planner/planner_src/Hybrid_a_star/hybrid_a_star.cpp
    ##planner/planner_src/Hybrid_a_star/node3d.cpp
    ##planner/planner_src/Hybrid_a_star/reeds_shepp_path.cpp
    ##planner/planner_src/Hybrid_a_star/discrete_points_math.cpp
    ##planner/planner_src/Hybrid_a_star/iterative_anchoring_smoother.cpp


    planner/planner_src/multilane/multilane.cpp

    # planner/planner_src/dynamic_routing.cpp
)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  message_generation
  gpscom
  # message_filters
  geometry_msgs
  object_msgs
  
  nav_msgs
  tf2_ros
  tf2_geometry_msgs
  tf
)

find_package(Eigen3 QUIET)
find_package(OsqpEigen QUIET)
find_package(qpOASES QUIET)
find_package(yaml-cpp REQUIRED)
## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)
find_package(OpenCV REQUIRED)

catkin_package(
 INCLUDE_DIRS include
#  LIBRARIES vehicle_plan
  CATKIN_DEPENDS roscpp rospy std_msgs message_runtime 
#  DEPENDS system_lib
)


###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${PROJECT_SOURCE_DIR}/src
  ${EIGEN3_INCLUDE_DIR}
  ${Boost_INCLUDE_DIRS}
  "/usr/include/suitesparse"

  "planning_base/common"
  planner/planner_include
  planner/planner_include/Frenet
  planner/planner_include/Lattice_planner
  planner/planner_include/Obstacle
  planner/planner_include/Polynomial
  planner/planner_include/QP
  planner/planner_include/Spline
  planner/planner_include/common
  planner/planner_include/path
  planner/planner_include/ReferenceLine
  planner/planner_include/multilane
  ##planner/planner_include/Hybrid_a_star
  planner/planner_include/hybrid_a_star_simple

)

file(GLOB SOURCES CONFIGURE_DEPENDS
      "planning_component/*.cpp"
      "reference_line/*.cpp"
      "global_routing/*.cpp"
      "mine_traffic_rule/*.cpp"
      "mine_traffic_rule/traffic_rules/*.cpp"
      "util/*.cpp"
      "util/planning_data/*.cpp"
      "planner/*.cpp"
      "planner/planner_src/hybrid_a_star_simple/*.cpp"

      )

add_executable(planning ${SOURCES} ${SRC_FILE})


## Add cmake target dependencies of the executable
## same as for the library above
add_dependencies(planning  ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS} )

find_library(OSQP_LIB NAMES osqp PATHS /usr/local/lib)

## Specify libraries to link a library or executable target against
target_link_libraries(planning
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
  ${OSQP_LIB} qpOASES   yaml-cpp 
)

catkin_install_python(PROGRAMS
  scripts/fake_perception_pub.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)