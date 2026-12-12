#include "controller.hpp"
#include "../components/components.hpp"
#include "../hardware/hardware.hpp"
#include "../macro/macro.hpp"
#include "liftstick.hpp" // LIFT STICK: remove this line

#include <cstdlib>

namespace Controller {

// Moving a stick past this cancels a running macro
constexpr int MACRO_CANCEL_STICK = 15;

void execute(const Controls &driver) {
  const int drive = driver.leftY.value();
  // LIFT STICK: remove the next line and use driver.rightX.value() for steer
  const LiftStick::Output stick = LiftStick::read(driver);
  const int steer = stick.steer;

  // A turn macro controls the drive until it finishes or a stick cancels it
  const bool stickInput =
      driver.leftY.past(MACRO_CANCEL_STICK) ||
      std::abs(steer) > MACRO_CANCEL_STICK;

  const bool turning = Macro::turn(driver.turnLeft.newPress(),
                                   driver.turnRight.newPress(), stickInput);

  // drive
  if (!turning) {
    chassis.arcade(drive, steer);
  }

  // lift still works during a turn
  if (driver.liftUp.pressed()) {
    Components::lift(95);
  } else if (driver.liftDown.pressed()) {
    Components::lift(-95);
  } else {
    Components::lift(0);
  }
  Components::liftRaw(stick.liftPower); // LIFT STICK: remove this line

  // claw: on one shared button, a tap opens and a hold runs the intake
  const bool shared = driver.clawIntake.id() == driver.clawOpen.id();
  Components::clawIntake(shared ? driver.clawIntake.held()
                                : driver.clawIntake.pressed());
  if (shared ? driver.clawOpen.tapped() : driver.clawOpen.released()) {
    Components::clawOpen();
  }

  // Toggle motor on the back: runs while held
  Components::toggle(driver.toggle.pressed());
}
} // namespace Controller
