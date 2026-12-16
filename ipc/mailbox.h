#pragma once

#include "mailbox_protocol.h"

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace ipc {

/*
 * Linux, same host, one owner (the robot) and one peer (vision). Each process
 * opens its own descriptor; the mapping is done once in the constructor.
 *
 * Publish and read are lock-free seqlocks: safe to call from the realtime
 * control loop. Read never blocks or allocates; a writer caught mid-copy
 * makes it return false after a bounded retry.
 *
 * Calls on one instance should still be serialized by the caller.
 */
class Mailbox {
 public:
  enum class Role { owner, peer };

  Mailbox(std::string name, Role role);
  ~Mailbox();
  Mailbox(const Mailbox&) = delete;
  Mailbox& operator=(const Mailbox&) = delete;

  /* Robot side: publish IMU attitude and gimbal velocities for vision. */
  void PublishState(const protocol::RobotToVision& state);

  /* Robot side: latest vision target. `sequence` changes when a new sample arrives. */
  bool ReadCommand(protocol::VisionCommand& command, std::uint32_t& sequence) const;

  /* Vision side (also used by the test): publish a target and read robot state. */
  void PublishCommand(const protocol::VisionCommand& command);
  bool ReadState(protocol::RobotToVision& state, std::uint32_t& sequence) const;

 private:
  using Region = protocol::Region;
  std::string name_;
  Role role_;
  int fd_;
  Region* region_;
};

}  // namespace ipc
