// TOGGLE
// The motor on the back of the robot that flips the toggle. Runs while held.
#include "components.hpp"

namespace {
// Speed while running, in rpm (green motor, 200 max)
<<<<<<< Updated upstream:BTeam/src/components/mountedtoggle.cc
constexpr int MOUNTED_TOGGLE_VELOCITY = 150;
=======
constexpr int TOGGLE_VELOCITY = 100;
>>>>>>> Stashed changes:BTeam/src/components/toggle.cc
} // namespace

namespace Components {

// Called every loop by driver control, so no task of its own
void toggle(bool run) {
  if (run) {
    Hardware::toggle.move_velocity(TOGGLE_VELOCITY);
  } else {
    Hardware::toggle.brake();
  }
}

} // namespace Components
