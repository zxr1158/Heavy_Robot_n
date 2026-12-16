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
    state.q[0] = 0.9F;
    state.q[1] = 0.1F;
    state.q[2] = 0.2F;
    state.q[3] = 0.3F;
    state.yaw_vel = -0.5F;
    state.pitch_vel = 0.1F;
    owner.PublishState(state);

    const auto pid = fork();
    check(pid >= 0, "fork failed");
    if (pid == 0) {
      try {
        Mailbox peer(name, Mailbox::Role::peer);
        RobotToVision got{};
        std::uint32_t seq = 0U;
        check(peer.ReadState(got, seq), "peer missing robot state");
        check(got.q[0] == 0.9F && got.q[1] == 0.1F &&
                  got.q[2] == 0.2F && got.q[3] == 0.3F,
              "quaternion mismatch");
        check(got.yaw_vel == -0.5F && got.pitch_vel == 0.1F,
              "gimbal velocity mismatch");
        check(got.bullet_speed == 0.0F && got.bullet_count == 0U &&
                  got.enemy_color == 0U,
              "reserved fields changed");

        VisionCommand command{};
        command.mode = 2U;
        command.yaw = -0.4F;
        command.yaw_vel = 0.5F;
        command.yaw_acc = 0.25F;
        command.pitch = 0.15F;
        command.pitch_vel = -0.1F;
        command.pitch_acc = -0.05F;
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
    check(command.mode == 2U && command.yaw == -0.4F &&
              command.yaw_vel == 0.5F && command.yaw_acc == 0.25F &&
              command.pitch == 0.15F && command.pitch_vel == -0.1F &&
              command.pitch_acc == -0.05F,
          "command mismatch");
    const std::uint32_t first_sequence = sequence;
    state.yaw_vel = 0.0F;
    state.pitch_vel = 0.0F;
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
        sample.yaw_vel = value;
        sample.pitch_vel = -value;
        owner.PublishState(sample);
      }
      stop.store(true, std::memory_order_release);
    });
    while (!stop.load(std::memory_order_acquire)) {
      RobotToVision sample{};
      std::uint32_t seq = 0U;
      if (owner.ReadState(sample, seq)) {
        if (sample.yaw_vel != -sample.pitch_vel) {
          torn.store(true, std::memory_order_relaxed);
        }
      }
    }
    writer.join();
    check(!torn.load(), "torn state observed");
    std::uint32_t final_seq = 0U;
    RobotToVision final_state{};
    check(owner.ReadState(final_state, final_seq), "final state missing");
    check(final_state.yaw_vel == 200000.0F, "final state wrong");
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
