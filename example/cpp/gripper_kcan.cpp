#include <kcan_sdk_user.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <thread>

constexpr float kOpening = 0.5f;  // 0.0 closed .. 1.0 fully open (82.8 mm)
constexpr int kJointCount = 6;    // the gripper is node 7, so the arm stays at 6

static volatile std::sig_atomic_t running = 1;

int main() {
  std::signal(SIGINT, [](int) { running = 0; });

  kcan_user::KcanUserSDK sdk(kJointCount);
  if (!sdk.connect("192.168.1.9", 20000, 20001)) return 1;

  const auto fail = [&](const char* msg) {
    std::fprintf(stderr, "%s\n", msg);
    sdk.send_stop();
    sdk.disconnect();
    return 1;
  };

  if (!sdk.send_operational(7, 0.005f)) return fail("send_operational failed");

  while (running) {
    sdk.send_gripper_command(kOpening);
    const auto g = sdk.get_gripper_state();
    std::printf("\rpos %6.2f mm  vel %+7.2f mm/s  torque %+.3f Nm", g.position, g.velocity, g.torque);
    std::fflush(stdout);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  sdk.send_stop();
  sdk.disconnect();
  return 0;
}
