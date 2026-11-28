cmake_minimum_required(VERSION 3.8)
project(kinova_gen3_ros2)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rammp_arm_interfaces REQUIRED)
find_package(rammp_common_interfaces REQUIRED)
find_package(kinova_lowlevel CONFIG REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rammp_curobo_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(std_srvs REQUIRED)
find_package(urdf REQUIRED)
find_package(rammp_orchestrator_interfaces REQUIRED)
find_package(jsoncpp REQUIRED)

add_library(message_mapping src/message_mapping.cpp)
target_include_directories(message_mapping PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(message_mapping rclcpp rammp_arm_interfaces trajectory_msgs sensor_msgs)
target_link_libraries(message_mapping kinova_lowlevel::kinova_lowlevel)

add_library(goal_router src/goal_router.cpp)
target_include_directories(goal_router PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(goal_router kinova_lowlevel::kinova_lowlevel)

add_library(curobo_plan_client src/curobo_plan_client.cpp)
target_include_directories(curobo_plan_client PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(curobo_plan_client
  rclcpp rclcpp_action rammp_arm_interfaces rammp_curobo_interfaces geometry_msgs trajectory_msgs)

# The high-level "go to a goal" action servers. Header-only: the lifecycle is
# the PlannedMoveServer<ActionT> template and each concrete server is a thin
# subclass, so there is no translation unit of its own to compile.
add_library(planned_move_servers INTERFACE)
target_include_directories(planned_move_servers INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(planned_move_servers INTERFACE
  rclcpp rclcpp_action rammp_arm_interfaces geometry_msgs)
target_link_libraries(planned_move_servers INTERFACE
  goal_router curobo_plan_client message_mapping kinova_lowlevel::kinova_lowlevel)

add_library(ros2_backend src/ros2_backend.cpp)
target_include_directories(ros2_backend PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(ros2_backend rclcpp rclcpp_action rammp_arm_interfaces sensor_msgs
  geometry_msgs diagnostic_msgs diagnostic_updater)
target_link_libraries(ros2_backend message_mapping kinova_lowlevel::kinova_lowlevel)

# Reads the latched model arm_state_publisher renders, and derives the
# /joint_states names from it, at startup before the RT loop; then watches for
# a different model, off the RT path.
add_library(robot_description src/robot_description.cpp)
target_include_directories(robot_description PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(robot_description rclcpp std_msgs urdf)

# The ROS face of core's ArbitrationSink: ownership services, /estop, /control_status
# and the REP 107 /diagnostics contribution. Holds only an ArbitrationSink&.
add_library(arbitration_server src/arbitration_server.cpp)
target_include_directories(arbitration_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(arbitration_server
  rclcpp rammp_common_interfaces std_msgs diagnostic_msgs diagnostic_updater)
target_link_libraries(arbitration_server kinova_lowlevel::kinova_lowlevel)

# The ROS face of core's StreamSink: session services, setpoint topics, /stream_status.
add_library(stream_server src/stream_server.cpp)
target_include_directories(stream_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(stream_server rclcpp rammp_arm_interfaces geometry_msgs std_msgs)
# message_mapping: the ImpedanceGains conversion and its rejection text are the
# action tier's seam too, so the streaming tier shares one copy.
target_link_libraries(stream_server message_mapping kinova_lowlevel::kinova_lowlevel)

# The ROS face of core's GripperSink: /setpoint/gripper in, /gripper_state out, plus the
# REP 107 /diagnostics contribution. Holds only a GripperSink&.
add_library(gripper_server src/gripper_server.cpp)
target_include_directories(gripper_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(gripper_server
  rclcpp rammp_arm_interfaces diagnostic_msgs diagnostic_updater)
target_link_libraries(gripper_server message_mapping kinova_lowlevel::kinova_lowlevel)

# The ROS face of core's ArmLink: /clear_faults and the "Arm link" /diagnostics
# entry. Holds only an ArmLink&.
add_library(link_server src/link_server.cpp)
target_include_directories(link_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(link_server
  rclcpp std_srvs diagnostic_msgs diagnostic_updater)
target_link_libraries(link_server kinova_lowlevel::kinova_lowlevel)

# The ROS face of core's contact detector: /set_contact_thresholds, the
# "Contact detection" /diagnostics entry and the opt-in
# /contact_monitor/residual debug topic, plus the read-only startup
# parameters. Holds only a CommandSink&.
add_library(contact_server src/contact_server.cpp src/contact_params.cpp)
target_include_directories(contact_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(contact_server
  rclcpp rammp_arm_interfaces sensor_msgs diagnostic_msgs diagnostic_updater)
target_link_libraries(contact_server kinova_lowlevel::kinova_lowlevel)

# The global_speed_scale parameter (driver #114) and its "Speed scale"
# /diagnostics entry. Holds only a CommandSink&.
add_library(speed_scale_param src/speed_scale_param.cpp)
target_include_directories(speed_scale_param PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(speed_scale_param rclcpp diagnostic_msgs diagnostic_updater)
target_link_libraries(speed_scale_param kinova_lowlevel::kinova_lowlevel)

# Held-object stabilization, ROS-free: the law (pure) and the state machine that
# takes and gives up the arm (core ports only). The ROS face is
# stabilization_server.
add_library(stabilizer src/stabilizer_law.cpp src/stabilizer.cpp)
target_include_directories(stabilizer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(stabilizer kinova_lowlevel::kinova_lowlevel)

add_library(stabilization_server src/stabilization_server.cpp)
target_include_directories(stabilization_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(stabilization_server
  rclcpp rammp_orchestrator_interfaces diagnostic_msgs diagnostic_updater)
target_link_libraries(stabilization_server stabilizer JsonCpp::JsonCpp)

add_executable(kinova_gen3_node src/bringup_node.cpp)
ament_target_dependencies(kinova_gen3_node rclcpp rclcpp_action rammp_arm_interfaces geometry_msgs)
target_link_libraries(kinova_gen3_node
  ros2_backend robot_description planned_move_servers goal_router curobo_plan_client
  message_mapping arbitration_server stream_server gripper_server link_server
  contact_server speed_scale_param stabilization_server kinova_lowlevel::kinova_lowlevel)
option(KINOVA_ENABLE_KORTEX "Link the real KortexTransport path" OFF)
if(NOT KINOVA_ENABLE_KORTEX)
  target_compile_definitions(kinova_gen3_node PRIVATE KINOVA_NO_KORTEX)
endif()
# kinova_lowlevel links pinocchio (shared libs under the cmeel prefix) with no
# RPATH of its own (static lib); without this the installed node can't find
# libpinocchio_*.so at runtime even though it links/builds fine.
set_target_properties(kinova_gen3_node PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
install(TARGETS kinova_gen3_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ../models DESTINATION share/${PROJECT_NAME} OPTIONAL)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(message_mapping_test test/message_mapping_test.cpp)
  target_link_libraries(message_mapping_test message_mapping)
  ament_target_dependencies(message_mapping_test rammp_arm_interfaces sensor_msgs)

  # Proves the two failures this tier exists to prevent: a cancel silently refused
  # under kEnforced, and an e-stop that cannot get past a busy arbiter.
  ament_add_gtest(arbitration_integration_test test/arbitration_integration_test.cpp)
  target_link_libraries(arbitration_integration_test kinova_lowlevel::kinova_lowlevel)

  ament_add_gtest(stream_server_test test/stream_server_test.cpp)
  target_include_directories(stream_server_test PRIVATE test)
  target_link_libraries(stream_server_test stream_server)
  ament_target_dependencies(stream_server_test rclcpp rammp_arm_interfaces geometry_msgs)

  ament_add_gtest(gripper_server_test test/gripper_server_test.cpp)
  target_include_directories(gripper_server_test PRIVATE test)
  target_link_libraries(gripper_server_test gripper_server ros2_backend)
  ament_target_dependencies(gripper_server_test
    rclcpp rammp_arm_interfaces sensor_msgs diagnostic_msgs diagnostic_updater)

  ament_add_gtest(link_server_test test/link_server_test.cpp)
  target_link_libraries(link_server_test link_server)
  ament_target_dependencies(link_server_test
    rclcpp std_srvs diagnostic_msgs diagnostic_updater)

  ament_add_gtest(contact_server_test test/contact_server_test.cpp)
  target_include_directories(contact_server_test PRIVATE test)
  target_link_libraries(contact_server_test contact_server)
  ament_target_dependencies(contact_server_test
    rclcpp rammp_arm_interfaces sensor_msgs diagnostic_msgs diagnostic_updater)

  ament_add_gtest(speed_scale_param_test test/speed_scale_param_test.cpp)
  target_link_libraries(speed_scale_param_test speed_scale_param)
  ament_target_dependencies(speed_scale_param_test rclcpp diagnostic_msgs diagnostic_updater)

  ament_add_gtest(contact_params_test test/contact_params_test.cpp)
  target_link_libraries(contact_params_test contact_server)
  ament_target_dependencies(contact_params_test rclcpp)

  ament_add_gtest(ros2_backend_test test/ros2_backend_test.cpp)
  target_include_directories(ros2_backend_test PRIVATE test)
  target_link_libraries(ros2_backend_test ros2_backend)
  ament_target_dependencies(ros2_backend_test
    rclcpp rclcpp_action rammp_arm_interfaces trajectory_msgs)

  ament_add_gtest(arbitration_server_test test/arbitration_server_test.cpp)
  target_include_directories(arbitration_server_test PRIVATE test)
  target_link_libraries(arbitration_server_test arbitration_server)
  ament_target_dependencies(arbitration_server_test
    rclcpp rammp_common_interfaces diagnostic_msgs diagnostic_updater)

  ament_add_gtest(goal_router_test test/goal_router_test.cpp)
  target_link_libraries(goal_router_test goal_router)

  ament_add_gtest(curobo_plan_client_test test/curobo_plan_client_test.cpp)
  target_include_directories(curobo_plan_client_test PRIVATE test)
  target_link_libraries(curobo_plan_client_test curobo_plan_client)
  ament_target_dependencies(curobo_plan_client_test
    rclcpp rclcpp_action rammp_arm_interfaces rammp_curobo_interfaces geometry_msgs)

  ament_add_gtest(goto_ee_pose_integration_test test/goto_ee_pose_integration_test.cpp)
  target_include_directories(goto_ee_pose_integration_test PRIVATE test)
  target_link_libraries(goto_ee_pose_integration_test
    planned_move_servers goal_router curobo_plan_client message_mapping)
  ament_target_dependencies(goto_ee_pose_integration_test
    rclcpp rclcpp_action rammp_arm_interfaces rammp_curobo_interfaces geometry_msgs)

  ament_add_gtest(goto_joint_config_integration_test
    test/goto_joint_config_integration_test.cpp)
  target_include_directories(goto_joint_config_integration_test PRIVATE test)
  target_link_libraries(goto_joint_config_integration_test
    planned_move_servers goal_router curobo_plan_client message_mapping)
  ament_target_dependencies(goto_joint_config_integration_test
    rclcpp rclcpp_action rammp_arm_interfaces rammp_curobo_interfaces geometry_msgs)

  ament_add_gtest(goto_preset_integration_test test/goto_preset_integration_test.cpp)
  target_include_directories(goto_preset_integration_test PRIVATE test)
  target_link_libraries(goto_preset_integration_test
    planned_move_servers goal_router curobo_plan_client message_mapping)
  ament_target_dependencies(goto_preset_integration_test
    rclcpp rclcpp_action rammp_arm_interfaces rammp_curobo_interfaces geometry_msgs)

  # GoToEEPoses and GoToJointConfigs: legs chained, blended, executed once.
  ament_add_gtest(goto_many_integration_test test/goto_many_integration_test.cpp)
  target_include_directories(goto_many_integration_test PRIVATE test)
  target_link_libraries(goto_many_integration_test
    planned_move_servers goal_router curobo_plan_client message_mapping)
  ament_target_dependencies(goto_many_integration_test
    rclcpp rclcpp_action rammp_arm_interfaces rammp_curobo_interfaces geometry_msgs)
  ament_add_gtest(stabilizer_law_test test/stabilizer_law_test.cpp)
  target_link_libraries(stabilizer_law_test stabilizer)
  ament_add_gtest(stabilizer_test test/stabilizer_test.cpp)
  target_include_directories(stabilizer_test PRIVATE test)
  target_link_libraries(stabilizer_test stabilizer)
  ament_add_gtest(stabilization_server_test test/stabilization_server_test.cpp)
  target_include_directories(stabilization_server_test PRIVATE test)
  target_link_libraries(stabilization_server_test stabilization_server)
  ament_target_dependencies(stabilization_server_test
    rclcpp rammp_orchestrator_interfaces diagnostic_msgs)

  ament_add_gtest(robot_description_test test/robot_description_test.cpp)
  target_link_libraries(robot_description_test robot_description)
  ament_target_dependencies(robot_description_test rclcpp std_msgs)
endif()

ament_package()
