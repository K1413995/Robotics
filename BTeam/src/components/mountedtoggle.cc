// MOUNTED TOGGLE
// The motor on the back of the robot that flips the toggle. Runs while held.
// (The lift-and-drive version is the macro toggle, macro/macrotoggle.cc)
#include "components.hpp"

namespace {
// Speed while running, in rpm (green motor, 200 max)
constexpr int MOUNTED_TOGGLE_VELOCITY = 100;
} // namespace

namespace Components {

// Called every loop by driver control, so no task of its own
void mountedToggle(bool run) {
  if (run) {
    Hardware::mountedToggle.move_velocity(MOUNTED_TOGGLE_VELOCITY);
  } else {
    Hardware::mountedToggle.brake();
  }
}

} // namespace Components
