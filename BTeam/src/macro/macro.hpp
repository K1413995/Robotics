#pragma once

namespace Macro {
// MACRO TOGGLE (macrotoggle.cc)
// Flips the toggle with the lift and drive (the motor on the back is the
// mounted toggle, see components.hpp).
// Sequence: lift to the angle, back up, raise the lift, nudge forward.
// Call every loop. Returns true while the macro is controlling the robot.
// driverInput cancels it, unless that input was already held when it started.
// A few seconds after the last toggle in a row, the lift goes back to where it
// was before the first one. liftInput (lift buttons or stick) skips that.
bool macroToggle(bool pressed, bool driverInput, bool liftInput);
// Stops the macro toggle right away, holds the lift, and skips going back
void cancelMacroToggle();

// MOVEMENT (movement.cc)
// Starts the task that runs the turns, call once in initialize()
void startMovement();
// Left and right turn to the next cardinal direction. Extra presses during a
// turn add or remove 90 degrees. Call every loop with new presses only.
// Returns true while the macro is controlling the drive.
// stickInput cancels it, unless the stick was already held when it started.
bool turn(bool left, bool right, bool stickInput);
// Stops the turn right away
void cancelTurn();

// Stops every macro
inline void cancel() {
  cancelMacroToggle();
  cancelTurn();
}
} // namespace Macro
