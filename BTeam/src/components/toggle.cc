
#include "components.hpp"
#include "pros/rtos.hpp"

#include <atomic>
#include <cstdint>

namespace {
constexpr int CLAW_TOGGLE_VELOCITY = 100;

std::atomic<bool> clawToggleHeld{false};

void runClawToggle() {
  while (true) {
    if (clawToggleHeld.load()) {
      Hardware::toggle.move_velocity(CLAW_TOGGLE_VELOCITY);
    } else {
      Hardware::toggle.brake();
    }
  }
}
} // namespace

namespace Components {

void startClawToggle() {
  static pros::Task clawToggleTask(runClawToggle, "Claw Toggle");
}

void clawToggle(bool held) {
  clawToggleHeld = held;
}

} // namespace Components
