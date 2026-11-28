// kinova_gen3_ros2/include/kinova_gen3_ros2/control_ended.h
#pragma once
namespace kinova_gen3_ros2 {
// How an owner's control ended, as ArbitrationServer reports it to the
// in-process stabilizer: only a normal /release_control arms it.
enum class ControlEnded { kReleased, kRevoked, kEstopped };
} // namespace kinova_gen3_ros2
