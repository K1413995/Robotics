// AUTONS
// Each auton is one sequence, top to bottom. Write points for the LEFT side,
// in centimeters (Jerry.io), and they flip for the right side on their own.
// Moves start and return right away, so after each one wait with:
//   if (!finished()) return;
// The moves and waits are explained in autonhelpers.hpp
#include "auton.hpp"
#include "../components/liftconfig.hpp"
#include "autonconfig.hpp"
#include "autonhelpers.hpp"
#include "mcl.hpp"
#include "../interface/interface.hpp"
#include "position.hpp"

#include <cmath>
#include <cstdint>

namespace Auton {
namespace {

// FIELD SPOTS, Jerry.io centimeters, left side (the right side flips itself)
// Our alliance goal, where every pin and cup gets stacked
constexpr float GOAL_X = 119;
constexpr float GOAL_Y = -59;
// The match load row, through the middle of the loader. The robot starts here
constexpr float LOAD_Y = -150;
// Robot center when the claw is right on the pin and cup in the loader.
// The last run (160, then a push) went about an inch too deep and grabbed the
// loader's sides. To measure it: put the robot at the perfect intake spot by
// hand, tape from our wall to the robot's center, LOAD_X = 178.3 - that
constexpr float LOAD_X = 157.5;
// Where it turns between the loader and the goal. Any closer to the loader and
// the back corners or the claw swing into it
constexpr float TURN_X = 136;
// From the robot's turning center to the middle of a held pin, in cm.
// The robot stops this far short of the goal, on the line it came in on.
// 16 is what worked before MCL: the old -68 plus 7 cm of odometry error
constexpr float PIN_AHEAD = 16;

// The two pins lying on the ground at (120, -120), along our wall. They sit
// right on the loader-goal line, so the preload run pushes them toward the
// middle first
constexpr float START_CLEAR_X = 142; // off the loader, far enough to turn
constexpr float SWEEP_Y = -120;      // pushes along this row, the pins' middle
constexpr float SWEEP_START_X = 146; // drives up beside them to here first
constexpr float SWEEP_END_X = 108;   // pushes until the robot's center is here

// LIFT, degrees on the brain screen
constexpr double PRELOAD_LIFT = 24; // carry height for the preload
constexpr double RELEASE_DROP = 2;  // lowers this much onto the goal, lets go
constexpr double STACK_STEP = 14.5; // GUESS: each stack carries this much higher
constexpr double LIFT_BOTTOM = LiftConfig::MIN_ANGLE; // intake height

// LOADS after the preload: 3 makes 4 pins and cups
constexpr int LOADS = 3;

// TIMES, in milliseconds
constexpr std::uint32_t INTAKE_MS = 600;       // GUESS: intake at the loader
constexpr std::uint32_t INTAKE_EXTRA_MS = 250; // keeps pulling while backing out
// How long the claw gets to open before backing off the goal. It takes about
// 500 ms to open all the way. Backing out sooner dragged the pin off (video)
constexpr std::uint32_t CLAW_RELEASE = 300;
// Backs off the goal this long before lowering, so the claw clears the stack
constexpr std::uint32_t LIFT_CLEAR_MS = 250;

// MOVE STYLES
// FLOW: rolls into the next move instead of stopping. minSpeed keeps it
// moving, earlyExitRange ends the move that many inches early.
// Plain moves (no style) slow down and stop on the spot, used where it has
// to be exact: the loader and the goal
constexpr lemlib::MoveToPointParams FLOW{.minSpeed = 50, .earlyExitRange = 2};
constexpr lemlib::MoveToPointParams FLOW_BACK{
    .forwards = false, .minSpeed = 50, .earlyExitRange = 2};
// Turns that end within 8 degrees, the drive after steers out the rest
constexpr lemlib::TurnToHeadingParams TURN_FLOW{.minSpeed = 30,
                                                .earlyExitRange = 8};
constexpr lemlib::TurnToPointParams FACE_FLOW{.minSpeed = 30,
                                              .earlyExitRange = 8};

struct Spot {
  float x;
  float y;
};

// Where the robot stops so the held pin is over the goal, coming straight
// from (fromX, fromY): PIN_AHEAD short of the goal, on that line
Spot dropFrom(float fromX, float fromY) {
  const float dx = GOAL_X - fromX;
  const float dy = GOAL_Y - fromY;
  const float length = std::hypot(dx, dy);
  return {GOAL_X - dx / length * PIN_AHEAD, GOAL_Y - dy / length * PIN_AHEAD};
}

} // namespace

// PRELOAD + 3 MATCH LOADS, all stacked on our goal.
// The preload run clears the ground pins and ends at the turn spot. From there
// every stack goes the same way, in one straight line each way:
//   turn spot -> goal, drop, back to the turn spot, turn to the wall,
//   into the loader, intake, back to the turn spot
void match(Settings::Side side) {
  begin(side);
  Components::liftTo(PRELOAD_LIFT);

  // PRELOAD RUN
  // Off the loader, then up beside the ground pins (x 146 clears them)
  pointTo(START_CLEAR_X, LOAD_Y, 800, FLOW);
  if (!finished()) return;
  turnTo(0, 700, TURN_FLOW);
  if (!finished()) return;
  pointTo(SWEEP_START_X, SWEEP_Y, 1000, FLOW);
  if (!finished()) return;
  // Face the middle and push both pins out of the loader-goal line
  turnTo(270, 700, TURN_FLOW);
  if (!finished()) return;
  pointTo(SWEEP_END_X, SWEEP_Y, 1200, FLOW);
  if (!finished()) return;
  // Back off the pins to the turn spot, where every stack starts from
  pointTo(TURN_X, LOAD_Y, 1200, FLOW_BACK);
  if (!finished()) return;

  const Spot drop = dropFrom(TURN_X, LOAD_Y);
  for (int stack = 0; stack <= LOADS; stack++) {
    const double carry = PRELOAD_LIFT + STACK_STEP * stack;

    // LOAD (the preload is already in the claw)
    if (stack > 0) {
      // Square to the wall, so the claw goes straight into the loader
      turnTo(90, 900);
      if (!finished()) return;
      pointTo(LOAD_X, LOAD_Y, 1000);
      if (!waitUntilNear(LOAD_X, LOAD_Y, 6)) return;
      Components::clawIntake(true);
      if (!finished() || !liftNear(LIFT_BOTTOM, 3, 300)) return;
      if (!wait(INTAKE_MS)) return;

      // Back out with the intake still pulling, then lift to carry height
      pointTo(TURN_X, LOAD_Y, 1000, FLOW_BACK);
      if (!wait(INTAKE_EXTRA_MS)) return;
      Components::clawIntake(false);
      Components::liftTo(carry);
      if (!finished()) return;
    }

    // SCORE: face the goal, drive in, lower 2 degrees and let go
    facePoint(GOAL_X, GOAL_Y, 900, FACE_FLOW);
    if (!finished()) return;
    pointTo(drop.x, drop.y, 1500);
    if (!finished() || !liftNear(carry, 2, 600)) return;
    Components::liftTo(carry - RELEASE_DROP);
    if (!liftNear(carry - RELEASE_DROP, 1, 400)) return;
    Components::clawOpen();
    if (!wait(CLAW_RELEASE)) return;

    // Straight back down the same line, lift down once clear of the stack
    pointTo(TURN_X, LOAD_Y, 1500, FLOW_BACK);
    if (!wait(LIFT_CLEAR_MS)) return;
    Components::liftTo(LIFT_BOTTOM);
    if (!finished()) return;
  }
}

void skills(Settings::Side side) {
  begin(side);
  // TODO: skills route
}

void run(Settings::Routine routine, Settings::Side side) {
  // MCL keeps the position corrected with the distance sensors while it runs
  Mcl::start();
  Interface::autonStarted();
  if (routine == Settings::Routine::Skills) {
    skills(side);
  } else {
    match(side);
  }
  Mcl::stop();
  Interface::autonEnded();
}

bool setStartPose(Settings::Side side) {
  return Position::setPos(AutonConfig::START_HEADING,
                          side == Settings::Side::Right ? "right" : "left");
}

} // namespace Auton
