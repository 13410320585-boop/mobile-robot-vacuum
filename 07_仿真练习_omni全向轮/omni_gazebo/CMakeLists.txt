cmake_minimum_required(VERSION 3.8)
project(omni_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)


# 添加可执行文件
add_executable(tf_trajectory_recorder
  src/tf_trajectory_recorder.cpp
)

# 链接依赖
ament_target_dependencies(tf_trajectory_recorder
  rclcpp
  tf2_ros
  nav_msgs
  geometry_msgs
)


install(TARGETS tf_trajectory_recorder
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY 
    launch
    urdf
    worlds
    meshes
  DESTINATION 
    share/${PROJECT_NAME}
  PATTERN "meshes/*.stl" PERMISSIONS OWNER_READ OWNER_WRITE GROUP_READ WORLD_READ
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

ament_package()
