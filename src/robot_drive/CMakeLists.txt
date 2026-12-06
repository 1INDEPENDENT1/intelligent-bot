cmake_minimum_required(VERSION 3.16)
project(robot_drive)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TrackCommand.msg"
  "msg/TrackDriveState.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs)
rosidl_get_typesupport_target(ros_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
ament_export_dependencies(rosidl_default_runtime)

add_library(robot_drive_core STATIC src/drive_policy.cpp src/motor_model.cpp)
set_target_properties(robot_drive_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(robot_drive_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(robot_drive_core PRIVATE -Wall -Wextra -Wpedantic)

add_library(robot_drive_ros STATIC src/drive_ros.cpp)
set_target_properties(robot_drive_ros PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(robot_drive_ros PUBLIC robot_drive_core rclcpp::rclcpp "${ros_typesupport}")
target_compile_options(robot_drive_ros PRIVATE -Wall -Wextra -Wpedantic)

add_library(robot_drive_system SHARED src/drive_system.cpp)
target_link_libraries(robot_drive_system PRIVATE
  robot_drive_ros gz-sim8::gz-sim8 gz-plugin2::register)
target_compile_options(robot_drive_system PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS robot_drive_system LIBRARY DESTINATION lib)

ament_python_install_package(robot_drive_model)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  set(drive_test_runner "${CMAKE_CURRENT_SOURCE_DIR}/test/run_isolated.py")
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_drive_core test/test_drive_core.cpp)
  target_link_libraries(test_drive_core robot_drive_core)
  ament_add_gtest(test_drive_ros test/test_drive_ros.cpp RUNNER "${drive_test_runner}")
  target_link_libraries(test_drive_ros robot_drive_ros)
  ament_add_pytest_test(test_drive_model test/test_drive_model.py)
  ament_add_pytest_test(test_drive_launch test/test_drive_launch.py NOCAPTURE)
  set_tests_properties(test_drive_launch PROPERTIES LABELS "pytest;gazebo")

  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(drive_test_worlds)
  foreach(voltage IN ITEMS 3 6)
    set(world "${CMAKE_CURRENT_BINARY_DIR}/drive_test_${voltage}.sdf")
    add_custom_command(OUTPUT "${world}"
      COMMAND ${CMAKE_COMMAND} -E env "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:$ENV{PYTHONPATH}"
        ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/test/generate_test_world.py"
        "${CMAKE_CURRENT_SOURCE_DIR}/../robot_description/urdf/robot.urdf"
        "${CMAKE_CURRENT_SOURCE_DIR}/../robot_description/worlds/minimal.sdf"
        "${CMAKE_CURRENT_SOURCE_DIR}/config/drive_model.yaml" "${voltage}" "${world}"
      DEPENDS test/generate_test_world.py config/drive_model.yaml robot_drive_model/model.py
        ../robot_description/urdf/robot.urdf ../robot_description/worlds/minimal.sdf
      VERBATIM)
    list(APPEND drive_test_worlds "${world}")
  endforeach()
  add_custom_target(drive_test_worlds DEPENDS ${drive_test_worlds})
  ament_add_gtest(test_drive_gazebo test/test_drive_gazebo.cpp
    RUNNER "${drive_test_runner}" TIMEOUT 420)
  target_link_libraries(test_drive_gazebo robot_drive_core robot_drive_ros gz-sim8::gz-sim8)
  target_compile_definitions(test_drive_gazebo PRIVATE
    ROBOT_DRIVE_BENCH_WORLD="${CMAKE_CURRENT_SOURCE_DIR}/test/worlds/motor_bench.sdf"
    ROBOT_DRIVE_TEST_WORLD_3="${CMAKE_CURRENT_BINARY_DIR}/drive_test_3.sdf"
    ROBOT_DRIVE_TEST_WORLD_6="${CMAKE_CURRENT_BINARY_DIR}/drive_test_6.sdf")
  add_dependencies(test_drive_gazebo drive_test_worlds robot_drive_system)
  set_tests_properties(test_drive_gazebo PROPERTIES LABELS "gtest;gazebo"
    ENVIRONMENT "GZ_SIM_SYSTEM_PLUGIN_PATH=${CMAKE_CURRENT_BINARY_DIR}:$ENV{GZ_SIM_SYSTEM_PLUGIN_PATH}")

endif()

ament_package()
