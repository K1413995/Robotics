#pragma once

// MCL (Monte Carlo Localization)
// Keeps the robot's position honest during auton, using the distance sensors.
//
// Odometry (tracking wheel + IMU) is smooth but its error only grows: a wheel
// that reads a bit long, sliding sideways, getting shoved at the loader.
// MCL keeps a few hundred guesses ("particles") of where the robot really is:
//   1. Every loop, each guess moves the way odometry says the robot moved,
//      plus a little randomness for how wrong odometry might be.
//   2. Each guess works out what every distance sensor SHOULD read from there
//      (the beam to the nearest wall). Guesses that match the real readings
//      score high, wrong ones score low.
//   3. Low scores are thrown away and high scores copied, so the cloud of
//      guesses gathers around the real position.
//   4. LemLib's position is nudged toward the middle of the cloud, a little at
//      a time, so a drive in progress doesn't jerk.
// Heading always comes from the IMU, MCL only fixes X and Y.
// Away from the walls (sensors out of range) it's just odometry.
// Settings are in autonconfig.hpp under MCL.

namespace Mcl {

// Starts tracking from where the robot is now. Auton::run calls this, after
// the start position has been read from the walls
void start();
// Stops nudging the position. Auton::run calls this when the auton ends
void stop();
bool running();

struct Status {
  bool running = false;
  float x = 0;       // inches, middle of the cloud
  float y = 0;       // inches
  float spreadX = 0; // inches, how sure it is: small = sure
  float spreadY = 0;
  int sensorsUsed = 0; // distance sensors that counted on the last loop
  int usedMask = 0;    // which ones: bit 0 left, bit 1 right, bit 2 back
  float fixedX = 0;    // inches MCL has moved the position since start()
  float fixedY = 0;
};
Status status();

} // namespace Mcl
