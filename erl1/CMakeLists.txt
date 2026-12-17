cmake_minimum_required(VERSION 3.8)
project(erl1)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(custom_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(plansys2_pddl_parser REQUIRED)
find_package(plansys2_msgs REQUIRED)
find_package(plansys2_domain_expert REQUIRED)
find_package(plansys2_planner REQUIRED)
find_package(plansys2_problem_expert REQUIRED)
find_package(plansys2_executor REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(treasure_hunt_interfaces REQUIRED)
find_package(aruco_opencv_msgs REQUIRED)

ament_python_install_package(scripts)

add_executable(VelocityNode src/velocity_node.cpp)
add_executable(MoveTo src/move_to_node.cpp)
add_executable(ClaimTreasure src/claim_treasure_node.cpp)
add_executable(PickKey src/pick_key_node.cpp)
add_executable(ReadClue src/read_clue_node.cpp)
add_executable(get_plan_and_execute src/getplan_and_execute.cpp)
add_executable(SearchMarker src/search_marker_node.cpp)
ament_target_dependencies(VelocityNode rclcpp std_msgs custom_msgs geometry_msgs)

ament_target_dependencies(get_plan_and_execute
  rclcpp
  plansys2_pddl_parser
  plansys2_msgs
  plansys2_domain_expert
  plansys2_planner
  plansys2_problem_expert
  plansys2_executor
  rclcpp_action
)

ament_target_dependencies(MoveTo
  rclcpp
  rclcpp_action
  plansys2_executor
  plansys2_msgs
  geometry_msgs
  nav2_msgs
)

ament_target_dependencies(ClaimTreasure
  rclcpp
  rclcpp_action
  plansys2_executor
  plansys2_msgs
  treasure_hunt_interfaces
)

ament_target_dependencies(PickKey
  rclcpp
  rclcpp_action
  plansys2_executor
  plansys2_msgs
  treasure_hunt_interfaces
)

ament_target_dependencies(ReadClue
  rclcpp
  rclcpp_action
  plansys2_executor
  plansys2_msgs
  treasure_hunt_interfaces
  aruco_opencv_msgs
  ament_index_cpp
)

ament_target_dependencies(SearchMarker
  rclcpp
  plansys2_executor
  geometry_msgs
  aruco_opencv_msgs
  ament_index_cpp
)
target_link_libraries(SearchMarker "-Wl,--no-as-needed" ament_index_cpp::ament_index_cpp "-Wl,--as-needed")

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

install(DIRECTORY
  launch
  worlds
  urdf
  rviz
  config
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
  VelocityNode
  MoveTo
  ClaimTreasure
  PickKey
  ReadClue
  get_plan_and_execute
  SearchMarker
  DESTINATION lib/${PROJECT_NAME}
)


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

install(PROGRAMS
  scripts/marker_display_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME RobotController
)

install(PROGRAMS
  scripts/treasure_finder.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME TreasureFinder
)

ament_package()
