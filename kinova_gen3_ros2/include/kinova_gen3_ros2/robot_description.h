// kinova_gen3_ros2/include/kinova_gen3_ros2/robot_description.h
#pragma once
#include <array>
#include <chrono>
#include <functional>
#include <optional>
#include <string>
#include <vector>
#include "rclcpp/rclcpp.hpp"
namespace kinova_gen3_ros2 {

// arm_state_publisher (kinova_gen3_description's description.launch.py) renders
// the model once, at launch, from the robot's mount file and publishes it here,
// latched. The driver reads it rather than a URDF file, so it cannot disagree
// with TF or with cuRobo -- including about the mount rotation, which is what
// gravity compensation depends on.
inline constexpr char kRobotDescriptionTopic[] = "/arm/robot_description";
// The 2F-85's one actuated joint; robot_state_publisher derives its five
// mimics.
inline constexpr char kGripperJoint[] = "arm_robotiq_85_left_knuckle_joint";

// Block until one message arrives on kRobotDescriptionTopic (RELIABLE +
// TRANSIENT_LOCAL, so a description published before we subscribed still
// arrives), or until `timeout`. nullopt on timeout or shutdown. Spins `node` on
// a private executor: call it before the node joins any other executor.
std::optional<std::string>
wait_for_robot_description(const rclcpp::Node::SharedPtr &node,
                           std::chrono::milliseconds timeout);

// Keep listening after startup: call `on_change` for every message on
// kRobotDescriptionTopic whose XML differs from `in_use` (the latched copy of
// the model in use arrives again on subscribe and is ignored). Hold the
// returned subscription for as long as it should watch. Not on the RT path.
rclcpp::SubscriptionBase::SharedPtr
watch_robot_description(const rclcpp::Node::SharedPtr &node, std::string in_use,
                        std::function<void()> on_change);

// The names /joint_states carries: `arm_joints` (the model's arm joints in
// chain order -- Dynamics::joint_names()) followed by kGripperJoint. Throws
// std::runtime_error naming the joint if the URDF does not declare it:
// robot_state_publisher matches by NAME, and a name it does not know freezes
// that part of TF silently.
std::vector<std::string> joint_state_names(const std::string &urdf_xml,
                                           std::vector<std::string> arm_joints);

// The orientation of arm_base_link in arm_mount -- the mount rotation the
// model is rendered with -- as a quaternion {w, x, y, z}, composed over every
// joint between them. The base IMU reports in arm_base_link; poses are in
// arm_mount. Throws std::runtime_error naming what is missing.
std::array<double, 4> base_in_mount(const std::string &urdf_xml);
} // namespace kinova_gen3_ros2
