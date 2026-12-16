#include "mailbox.h"

#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>

using ipc::Mailbox;
using namespace ipc::protocol;

void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

int main() try {
  const auto name = "/mailbox_test_" + std::to_string(getpid());
  {
    /* Peer before owner must fail. */
    try {
      Mailbox early(name, Mailbox::Role::peer);
      throw std::runtime_error("peer opened before owner");
    } catch (const std::system_error& e) {
      check(e.code().value() == ENOENT, "unexpected early-open error");
    }

    Mailbox owner(name, Mailbox::Role::owner);
    VisionCommand initial{};
    std::uint32_t sequence = 0U;
    check(!owner.ReadCommand(initial, sequence), "unexpected initial command");

    RobotToVision state{};
    state.timestamp_ns = 123456789LL;
    state.yaw.pos_rad = 0.25F;
    state.yaw.pos_total_rad = 1.5F;
    state.yaw.vel_rad_s = -0.5F;
    state.yaw.torque_nm = 0.75F;
    state.yaw.valid = 1U;
    state.pitch.pos_total_rad = -0.2F;
    state.pitch.vel_rad_s = 0.1F;
    state.pitch.valid = 1U;
    state.imu_quat.w = 0.9F;
    state.imu_quat.x = 0.1F;
    state.imu_quat.y = 0.2F;
    state.imu_quat.z = 0.3F;
    state.imu_quat.valid = 1U;
    owner.PublishState(state);

    const auto pid = fork();
    check(pid >= 0, "fork failed");
    if (pid == 0) {
      try {
        Mailbox peer(name, Mailbox::Role::peer);
        RobotToVision got{};
        std::uint32_t seq = 0U;
        check(peer.ReadState(got, seq), "peer missing robot state");
        check(got.yaw.valid == 1U && got.yaw.pos_rad == 0.25F &&
                  got.yaw.pos_total_rad == 1.5F &&
                  got.yaw.vel_rad_s == -0.5F && got.yaw.torque_nm == 0.75F,
              "yaw state mismatch");
        check(got.pitch.valid == 1U && got.pitch.pos_total_rad == -0.2F,
              "pitch state mismatch");
        check(got.imu_quat.valid == 1U && got.imu_quat.w == 0.9F &&
                  got.imu_quat.x == 0.1F && got.imu_quat.y == 0.2F &&
                  got.imu_quat.z == 0.3F,
              "quaternion mismatch");

        VisionCommand command{};
        command.timestamp_ns = 42;
        command.yaw_rad = -0.4F;
        command.pitch_rad = 0.15F;
        command.yaw_valid = 1U;
        command.pitch_valid = 1U;
        peer.PublishCommand(command);
      } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        _exit(1);
      }
      _exit(0);
    }
    int status = 0;
    check(waitpid(pid, &status, 0) == pid && WIFEXITED(status) &&
              WEXITSTATUS(status) == 0,
          "peer failed");
    VisionCommand command{};
    check(owner.ReadCommand(command, sequence), "missing vision command");
    check(command.yaw_valid == 1U && command.yaw_rad == -0.4F &&
              command.pitch_valid == 1U && command.pitch_rad == 0.15F,
          "command mismatch");
    const std::uint32_t first_sequence = sequence;
    state.yaw.pos_rad = 0.0F;
    state.pitch.pos_rad = 0.0F;
    owner.PublishState(state);
    RobotToVision again{};
    std::uint32_t state_sequence = 0U;
    check(owner.ReadState(again, state_sequence), "missing state");
    check(state_sequence != 0U, "zero state sequence");
    check(first_sequence != 0U, "zero command sequence");

    /* Seqlock stress: readers never observe a half-written pair. */
    std::atomic<bool> stop{false};
    std::atomic<bool> torn{false};
    std::thread writer([&] {
      for (std::uint32_t i = 1U; i <= 200000U; ++i) {
        RobotToVision sample{};
        const float value = static_cast<float>(i);
        sample.timestamp_ns = static_cast<std::int64_t>(i);
        sample.yaw.pos_rad = value;
        sample.pitch.pos_rad = -value;
        owner.PublishState(sample);
      }
      stop.store(true, std::memory_order_release);
    });
    while (!stop.load(std::memory_order_acquire)) {
      RobotToVision sample{};
      std::uint32_t seq = 0U;
      if (owner.ReadState(sample, seq)) {
        if (sample.yaw.pos_rad != -sample.pitch.pos_rad) {
          torn.store(true, std::memory_order_relaxed);
        }
      }
    }
    writer.join();
    check(!torn.load(), "torn state observed");
    std::uint32_t final_seq = 0U;
    RobotToVision final_state{};
    check(owner.ReadState(final_state, final_seq), "final state missing");
    check(final_state.yaw.pos_rad == 200000.0F, "final state wrong");
  }

  /* Owner destruction removes the name. */
  try {
    Mailbox peer(name, Mailbox::Role::peer);
    throw std::runtime_error("mailbox leaked");
  } catch (const std::system_error& e) {
    check(e.code().value() == ENOENT, "unexpected open error");
  }
  std::cout << "structured state/command roundtrip and seqlock passed\n";
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
