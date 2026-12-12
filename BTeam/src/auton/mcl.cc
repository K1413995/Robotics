// MCL (Monte Carlo Localization), explained in mcl.hpp
// Built from the usual particle filter steps (predict, score, resample), the
// way Aadish Verma's VEX write-up lays them out, but with a real beam-to-wall
// check per guess, sensor offsets, and a filter for readings that hit
// something other than a wall.
#include "mcl.hpp"
#include "../components/components.hpp"
#include "../hardware/hardware.hpp"
#include "autonconfig.hpp"
#include "pros/rtos.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

namespace Mcl {
namespace {

using namespace AutonConfig;

constexpr double MM_PER_INCH = 25.4;
constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;
constexpr double HALF_WIDTH = FIELD_WIDTH / 2;   // X walls
constexpr double HALF_LENGTH = FIELD_LENGTH / 2; // Y walls
// Guesses can't be closer than this to a wall, in inches
constexpr double WALL_KEEP_OUT = 1;

struct Sensor {
  pros::Distance *device;
  SensorOffset offset;
  double mountAngle; // direction it faces compared to the robot's front
};

// An offset of {0, 0} means it hasn't been measured, so that sensor is skipped
// (a wrong offset would pull the whole cloud the wrong way)
bool measured(const SensorOffset &offset) {
  return offset.forward != 0 || offset.right != 0;
}

const std::array<Sensor, 3> SENSORS{
    Sensor{&Hardware::leftDistance, LEFT_SENSOR_OFFSET, -90},
    Sensor{&Hardware::rightDistance, RIGHT_SENSOR_OFFSET, 90},
    Sensor{&Hardware::backDistance, BACK_SENSOR_OFFSET, 180},
};

// The guesses: positions in inches and how much each is trusted (sums to 1)
std::vector<double> guessX(MCL_PARTICLES);
std::vector<double> guessY(MCL_PARTICLES);
std::vector<double> weight(MCL_PARTICLES, 1.0 / MCL_PARTICLES);

std::mt19937 rng(12345);
std::normal_distribution<double> bell(0.0, 1.0);

std::atomic<bool> active{false};
std::atomic<bool> restart{false};
// For status(), written by the MCL task only
std::atomic<float> shownX{0}, shownY{0}, shownSpreadX{0}, shownSpreadY{0};
std::atomic<int> shownUsed{0}, shownMask{0};
std::atomic<float> shownFixedX{0}, shownFixedY{0};
// Written by the MCL task only
double fixedX = 0;
double fixedY = 0;

lemlib::Pose lastPose(0, 0, 0);

double keepInside(double value, double half) {
  return std::clamp(value, -half + WALL_KEEP_OUT, half - WALL_KEEP_OUT);
}

// Spread every guess around one spot, all trusted the same
void scatter(double x, double y, double spread) {
  for (int i = 0; i < MCL_PARTICLES; i++) {
    guessX[i] = keepInside(x + bell(rng) * spread, HALF_WIDTH);
    guessY[i] = keepInside(y + bell(rng) * spread, HALF_LENGTH);
    weight[i] = 1.0 / MCL_PARTICLES;
  }
}

// How far a beam from (x, y) going (dirX, dirY) travels before a wall.
// hitsXWall says which wall it reaches first
double beamToWall(double x, double y, double dirX, double dirY,
                  bool *hitsXWall = nullptr) {
  constexpr double TINY = 1e-6;
  double toX = 1e9;
  double toY = 1e9;
  if (dirX > TINY) {
    toX = (HALF_WIDTH - x) / dirX;
  } else if (dirX < -TINY) {
    toX = (-HALF_WIDTH - x) / dirX;
  }
  if (dirY > TINY) {
    toY = (HALF_LENGTH - y) / dirY;
  } else if (dirY < -TINY) {
    toY = (-HALF_LENGTH - y) / dirY;
  }
  if (hitsXWall) {
    *hitsXWall = toX < toY;
  }
  return std::max(0.0, std::min(toX, toY));
}

// 1. PREDICT: move every guess the way odometry moved, plus randomness
void predict(double dx, double dy, double turned, double theta) {
  const double forwardX = std::sin(theta);
  const double forwardY = std::cos(theta);
  const double rightX = std::cos(theta);
  const double rightY = -std::sin(theta);

  const double along = std::fabs(dx * forwardX + dy * forwardY);
  const double still = MCL_NOISE_STILL + MCL_NOISE_PER_DEGREE * turned;
  const double forwardNoise = still + MCL_NOISE_FORWARD * along;
  const double sideNoise = still + MCL_NOISE_SIDEWAYS * along;

  for (int i = 0; i < MCL_PARTICLES; i++) {
    const double f = bell(rng) * forwardNoise;
    const double s = bell(rng) * sideNoise;
    guessX[i] = keepInside(guessX[i] + dx + f * forwardX + s * rightX,
                           HALF_WIDTH);
    guessY[i] = keepInside(guessY[i] + dy + f * forwardY + s * rightY,
                           HALF_LENGTH);
  }
}

void average(double &x, double &y, double &spreadX, double &spreadY) {
  x = 0;
  y = 0;
  for (int i = 0; i < MCL_PARTICLES; i++) {
    x += weight[i] * guessX[i];
    y += weight[i] * guessY[i];
  }
  double varX = 0;
  double varY = 0;
  for (int i = 0; i < MCL_PARTICLES; i++) {
    varX += weight[i] * (guessX[i] - x) * (guessX[i] - x);
    varY += weight[i] * (guessY[i] - y) * (guessY[i] - y);
  }
  spreadX = std::sqrt(varX);
  spreadY = std::sqrt(varY);
}

// 2. SCORE: compare every sensor's reading to what each guess expects.
// Returns how many sensors counted
int score(double theta, double middleX, double middleY, int &usedMask) {
  std::vector<double> logScore(MCL_PARTICLES, 0.0);
  const double squareEnough = std::cos(MCL_MAX_BEAM_ANGLE * DEG_TO_RAD);
  int used = 0;
  usedMask = 0;

  for (std::size_t s = 0; s < SENSORS.size(); s++) {
    const Sensor &sensor = SENSORS[s];
    if (!measured(sensor.offset)) {
      continue;
    }
    const std::int32_t mm = sensor.device->get_distance();
    // Also rejects 9999 (nothing seen) and PROS_ERR (unplugged)
    if (mm <= 0 || mm > MCL_MAX_RANGE_MM) {
      continue;
    }
    if (mm > 200 && sensor.device->get_confidence() < MIN_SENSOR_CONFIDENCE) {
      continue;
    }
    const double reading = mm / MM_PER_INCH;

    // Where the sensor sits and points on the field (heading is shared)
    const double offsetX = sensor.offset.right * std::cos(theta) +
                           sensor.offset.forward * std::sin(theta);
    const double offsetY = -sensor.offset.right * std::sin(theta) +
                           sensor.offset.forward * std::cos(theta);
    const double ray = theta + sensor.mountAngle * DEG_TO_RAD;
    const double dirX = std::sin(ray);
    const double dirY = std::cos(ray);

    // Checked from the middle of the cloud: skip beams that hit a wall at a
    // slant (the wide beam reads short), and readings far from what's
    // expected (a goal, a loader, another robot)
    bool hitsXWall = false;
    const double expected = beamToWall(middleX + offsetX, middleY + offsetY,
                                       dirX, dirY, &hitsXWall);
    const double square = std::fabs(hitsXWall ? dirX : dirY);
    if (square < squareEnough ||
        std::fabs(reading - expected) > MCL_MAX_DIFFERENCE) {
      continue;
    }

    const double sigma =
        MCL_SENSOR_NOISE_BASE + MCL_SENSOR_NOISE_PER_INCH * reading;
    for (int i = 0; i < MCL_PARTICLES; i++) {
      const double guessReading = beamToWall(guessX[i] + offsetX,
                                             guessY[i] + offsetY, dirX, dirY);
      const double z = (reading - guessReading) / sigma;
      // The small floor keeps one odd reading from wiping out good guesses
      logScore[i] += std::log(std::exp(-0.5 * z * z) + MCL_OUTLIER_FLOOR);
    }
    used++;
    usedMask |= 1 << s;
  }

  if (used == 0) {
    return 0;
  }
  const double best = *std::max_element(logScore.begin(), logScore.end());
  double total = 0;
  for (int i = 0; i < MCL_PARTICLES; i++) {
    weight[i] *= std::exp(logScore[i] - best);
    total += weight[i];
  }
  if (total <= 0 || !std::isfinite(total)) {
    // Nothing fits at all: keep the guesses, trust them all the same
    std::fill(weight.begin(), weight.end(), 1.0 / MCL_PARTICLES);
    return used;
  }
  for (double &w : weight) {
    w /= total;
  }
  return used;
}

// 3. RESAMPLE: copy trusted guesses, drop the rest. Only once the trust has
// piled onto a few guesses, so the cloud doesn't collapse too fast
void resample() {
  double sumSquares = 0;
  for (double w : weight) {
    sumSquares += w * w;
  }
  const double effective = 1.0 / sumSquares;
  if (effective >= MCL_PARTICLES * 0.5) {
    return;
  }

  // Low variance resampling: one random start, then even steps
  std::vector<double> newX(MCL_PARTICLES);
  std::vector<double> newY(MCL_PARTICLES);
  const double step = 1.0 / MCL_PARTICLES;
  double pointer = std::uniform_real_distribution<double>(0, step)(rng);
  double running = weight[0];
  int pick = 0;
  for (int i = 0; i < MCL_PARTICLES; i++) {
    while (pointer > running && pick < MCL_PARTICLES - 1) {
      running += weight[++pick];
    }
    newX[i] = guessX[pick];
    newY[i] = guessY[pick];
    pointer += step;
  }
  guessX.swap(newX);
  guessY.swap(newY);
  std::fill(weight.begin(), weight.end(), 1.0 / MCL_PARTICLES);
}

// 4. NUDGE: move LemLib's position part of the way toward the cloud
void nudge(double middleX, double middleY, double spreadX, double spreadY,
           const lemlib::Pose &odom) {
  auto step = [](double gap, double spread) {
    if (spread > MCL_MAX_SPREAD) {
      return 0.0; // not sure enough about this axis yet
    }
    return std::clamp(gap * MCL_CORRECTION_GAIN, -MCL_MAX_CORRECTION,
                      MCL_MAX_CORRECTION);
  };
  const double moveX = step(middleX - odom.x, spreadX);
  const double moveY = step(middleY - odom.y, spreadY);
  if (moveX == 0 && moveY == 0) {
    return;
  }
  // Read again right before setting, so motion since the loop began isn't lost
  const lemlib::Pose now = chassis.getPose();
  chassis.setPose(now.x + moveX, now.y + moveY, now.theta);
  // The next odometry change is measured from the corrected spot
  lastPose.x += moveX;
  lastPose.y += moveY;
  fixedX += moveX;
  fixedY += moveY;
}

void loop() {
  while (true) {
    if (!active.load()) {
      pros::delay(MCL_LOOP_MS);
      continue;
    }
    const std::uint32_t started = pros::millis();
    const lemlib::Pose pose = chassis.getPose();
    const double theta = pose.theta * DEG_TO_RAD;
    const double dx = pose.x - lastPose.x;
    const double dy = pose.y - lastPose.y;

    // A big jump means something set the position on purpose: start over there
    const bool fresh = restart.exchange(false);
    if (fresh) {
      fixedX = 0;
      fixedY = 0;
    }
    if (fresh || std::hypot(dx, dy) > MCL_RESTART_JUMP) {
      scatter(pose.x, pose.y, MCL_START_SPREAD);
    } else {
      predict(dx, dy, std::fabs(pose.theta - lastPose.theta), theta);
    }
    lastPose = pose;

    double x, y, spreadX, spreadY;
    average(x, y, spreadX, spreadY);
    int usedMask = 0;
    const int used = score(theta, x, y, usedMask);
    if (used > 0) {
      average(x, y, spreadX, spreadY);
      resample();
      nudge(x, y, spreadX, spreadY, pose);
    }

    shownX = static_cast<float>(x);
    shownY = static_cast<float>(y);
    shownSpreadX = static_cast<float>(spreadX);
    shownSpreadY = static_cast<float>(spreadY);
    shownUsed = used;
    shownMask = usedMask;
    shownFixedX = static_cast<float>(fixedX);
    shownFixedY = static_cast<float>(fixedY);

    const std::uint32_t spent = pros::millis() - started;
    pros::delay(spent < MCL_LOOP_MS ? MCL_LOOP_MS - spent : 1);
  }
}

} // namespace

void start() {
  if (!USE_MCL) {
    return;
  }
  static pros::Task task(loop, "MCL");
  restart = true;
  active = true;
}

void stop() { active = false; }

bool running() { return active.load(); }

Status status() {
  Status s;
  s.running = active.load();
  s.x = shownX.load();
  s.y = shownY.load();
  s.spreadX = shownSpreadX.load();
  s.spreadY = shownSpreadY.load();
  s.sensorsUsed = shownUsed.load();
  s.usedMask = shownMask.load();
  s.fixedX = shownFixedX.load();
  s.fixedY = shownFixedY.load();
  return s;
}

} // namespace Mcl
