// AUTON MAP, explained in automap.hpp
// Left: the Pinnacle field (same way up as Jerry.io and the route preview: our
// wall on the right, Y+ up). Right: position and what MCL is doing.
#include "automap.hpp"
#include "../auton/autonconfig.hpp"
#include "../auton/mcl.hpp"
#include "../components/components.hpp"
#include "../hardware/hardware.hpp"
#include "interface.hpp"
#include "pros/rtos.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>

namespace AutoMap {
namespace {

using namespace AutonConfig;

// SETTINGS
// Robot size in inches, only used to draw it
constexpr double ROBOT_LENGTH = 15;    // front to back
constexpr double ROBOT_WIDTH = 13.625; // side to side
// How often the map updates, in milliseconds
constexpr int REFRESH_MS = 50;
// The path gets a new point each time the robot moves this far, in inches
constexpr double TRAIL_STEP = 1;
constexpr int TRAIL_MAX = 300;

// COLORS
constexpr std::uint32_t BACKGROUND = 0x0B1220;
constexpr std::uint32_t PANEL = 0x182235;
constexpr std::uint32_t TRACK = 0x2B3750;
constexpr std::uint32_t WHITE = 0xFFFFFF;
constexpr std::uint32_t MUTED = 0x9AA6BA;
constexpr std::uint32_t GREEN = 0x34D399;
constexpr std::uint32_t YELLOW = 0xFBBF24;
constexpr std::uint32_t RED = 0xF87171;
constexpr std::uint32_t BLUE = 0x60A5FA;
constexpr std::uint32_t FIELD = 0x3A4150;
constexpr std::uint32_t WALL_COLOR = 0xC9CED6;
constexpr std::uint32_t TILE_LINE = 0x4B5363;
constexpr std::uint32_t TAPE = 0xE5E7EB;
constexpr std::uint32_t RED_GOAL = 0xE11D48;
constexpr std::uint32_t BLUE_GOAL = 0x0EA5E9;
constexpr std::uint32_t DARK_GOAL = 0x111318;
constexpr std::uint32_t POST = 0x8A8F99;
constexpr std::uint32_t PIN = 0xFDE047;
constexpr std::uint32_t PATH = 0xC4B5FD;

// LAYOUT, the brain's drawing area is 480 x 240
constexpr int MAP_X = 4;
constexpr int MAP_Y = 4;
constexpr int WALL = 2;
constexpr int FIELD_PX = 228; // inside the walls
constexpr int MAP_SIZE = FIELD_PX + 2 * WALL;
constexpr int PANEL_X = MAP_X + MAP_SIZE + 4;
constexpr int PANEL_WIDTH = 480 - PANEL_X - 4;
constexpr int PANEL_HEIGHT = MAP_SIZE;
constexpr int SENSOR_COLUMN = 70;

constexpr double CM = 1 / 2.54; // field pieces are in Jerry.io centimeters
constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;
constexpr double PX_PER_INCH = FIELD_PX / FIELD_WIDTH;
constexpr int NO_NUMBER = INT32_MIN;
constexpr int MISSING_NUMBER = INT32_MAX;
// The distance sensor returns this when it can't see anything
constexpr int NO_OBJECT_MM = 9999;

// Same order as the sensor list in mcl.cc, so MCL's "used" bits line up
struct MapSensor {
  pros::Distance *device;
  SensorOffset offset;
  double mountAngle;
  const char *name;
};
const std::array<MapSensor, 3> SENSORS{
    MapSensor{&Hardware::leftDistance, LEFT_SENSOR_OFFSET, -90, "Left"},
    MapSensor{&Hardware::rightDistance, RIGHT_SENSOR_OFFSET, 90, "Right"},
    MapSensor{&Hardware::backDistance, BACK_SENSOR_OFFSET, 180, "Back"},
};

// Set from the auton task, read on the display task
std::atomic<int> autonRuns{0};
std::atomic<bool> autonActive{false};

lv_obj_t *dashboardScreen = nullptr;
lv_obj_t *mapScreen = nullptr;

// Map
lv_obj_t *robotLine = nullptr;
lv_obj_t *headingLine = nullptr;
lv_obj_t *trailLine = nullptr;
lv_obj_t *cloudCircle = nullptr;
lv_obj_t *beamLines[3];
lv_point_precise_t robotPoints[5];
lv_point_precise_t headingPoints[2];
lv_point_precise_t trailPoints[TRAIL_MAX];
lv_point_precise_t beamPoints[3][2];
int trailCount = 0;
double trailX = 0;
double trailY = 0;

// Panel
struct Readout {
  lv_obj_t *label = nullptr;
  int shown = NO_NUMBER;
};
lv_obj_t *stateText = nullptr;
lv_obj_t *mclText = nullptr;
lv_obj_t *sensorDots[3];
Readout timeText, xText, yText, headingText, spreadText, fixedXText,
    fixedYText;
int shownRuns = 0;
int shownState = NO_NUMBER;
int shownMcl = NO_NUMBER;
int shownSensor[3] = {NO_NUMBER, NO_NUMBER, NO_NUMBER};
std::uint32_t startMs = 0;
std::uint32_t endMs = 0;

lv_obj_t *makeBox(lv_obj_t *parent, int x, int y, int width, int height,
                  std::uint32_t fill, int radius) {
  lv_obj_t *box = lv_obj_create(parent);
  lv_obj_remove_style_all(box);
  lv_obj_set_pos(box, x, y);
  lv_obj_set_size(box, width, height);
  lv_obj_set_style_bg_color(box, lv_color_hex(fill), 0);
  lv_obj_set_style_bg_opa(box, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(box, radius, 0);
  lv_obj_remove_flag(box, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_remove_flag(box, LV_OBJ_FLAG_CLICKABLE);
  return box;
}

lv_obj_t *makeText(lv_obj_t *parent, const lv_font_t *font, std::uint32_t color,
                   const char *text, int x, int y) {
  lv_obj_t *label = lv_label_create(parent);
  lv_obj_set_style_text_font(label, font, 0);
  lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
  lv_label_set_text(label, text);
  lv_obj_set_pos(label, x, y);
  return label;
}

lv_obj_t *makeLine(lv_obj_t *parent, std::uint32_t color, int width) {
  lv_obj_t *line = lv_line_create(parent);
  lv_obj_set_pos(line, 0, 0);
  lv_obj_set_style_line_color(line, lv_color_hex(color), 0);
  lv_obj_set_style_line_width(line, width, 0);
  lv_obj_set_style_line_rounded(line, true, 0);
  return line;
}

// Field inches to map pixels
double pxX(double x) { return WALL + FIELD_PX / 2.0 + x * PX_PER_INCH; }
double pxY(double y) {
  return WALL + FIELD_PX / 2.0 - y * FIELD_PX / FIELD_LENGTH;
}
lv_point_precise_t toPoint(double x, double y) {
  return {static_cast<lv_value_precise_t>(std::lround(pxX(x))),
          static_cast<lv_value_precise_t>(std::lround(pxY(y)))};
}

bool samePoints(const lv_point_precise_t *a, const lv_point_precise_t *b,
                int count) {
  for (int i = 0; i < count; i++) {
    if (a[i].x != b[i].x || a[i].y != b[i].y) {
      return false;
    }
  }
  return true;
}

// Only redraws a line when one of its pixels moved
void updateLine(lv_obj_t *line, lv_point_precise_t *shown,
                const lv_point_precise_t *fresh, int count) {
  if (samePoints(shown, fresh, count)) {
    return;
  }
  std::copy(fresh, fresh + count, shown);
  lv_line_set_points(line, shown, count);
}

void show(lv_obj_t *obj, bool visible) {
  if (visible) {
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_HIDDEN);
  } else {
    lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
  }
}

// A round or square piece centered on a Jerry.io spot, in centimeters
lv_obj_t *piece(lv_obj_t *map, double xCm, double yCm, int size,
                std::uint32_t color, int radius) {
  const int x = static_cast<int>(std::lround(pxX(xCm * CM))) - size / 2;
  const int y = static_cast<int>(std::lround(pxY(yCm * CM))) - size / 2;
  return makeBox(map, x, y, size, size, color, radius);
}

void buildField(lv_obj_t *map) {
  makeBox(map, WALL, WALL, FIELD_PX, FIELD_PX, FIELD, 0);

  // 6 x 6 tiles, with the white tape around the middle column
  const double tile = FIELD_WIDTH / 6;
  for (int i = 1; i < 6; i++) {
    const int at = static_cast<int>(std::lround(pxX(-FIELD_WIDTH / 2 + tile * i)));
    const bool tape = i == 2 || i == 4;
    makeBox(map, at - (tape ? 1 : 0), WALL, tape ? 2 : 1, FIELD_PX,
            tape ? TAPE : TILE_LINE, 0);
    const int row =
        static_cast<int>(std::lround(pxY(-FIELD_LENGTH / 2 + tile * i)));
    makeBox(map, WALL, row, FIELD_PX, 1, TILE_LINE, 0);
    if (tape) {
      const int left = static_cast<int>(std::lround(pxX(-tile)));
      const int right = static_cast<int>(std::lround(pxX(tile)));
      makeBox(map, left, row - 1, right - left, 2, TAPE, 0);
    }
  }

  // Goals (red on our wall's side, like the route preview's field image)
  for (int side : {-1, 1}) {
    piece(map, 119, 59 * side, 10, RED_GOAL, 3);
    piece(map, -119, 59 * side, 10, BLUE_GOAL, 3);
    lv_obj_t *dark = piece(map, 0, 119 * side, 10, DARK_GOAL, 3);
    lv_obj_set_style_border_color(dark, lv_color_hex(MUTED), 0);
    lv_obj_set_style_border_width(dark, 1, 0);
    // Short posts
    piece(map, 0, 59 * side, 6, POST, LV_RADIUS_CIRCLE);
    piece(map, 119 * side, 0, 6, POST, LV_RADIUS_CIRCLE);
  }
  lv_obj_t *middle = piece(map, 0, 0, 10, DARK_GOAL, 3);
  lv_obj_set_style_border_color(middle, lv_color_hex(MUTED), 0);
  lv_obj_set_style_border_width(middle, 1, 0);

  // Pins: pairs in front of each goal, and the ones around the middle
  for (int sx : {-1, 1}) {
    for (int sy : {-1, 1}) {
      piece(map, 119 * sx, 110 * sy, 4, PIN, LV_RADIUS_CIRCLE);
      piece(map, 119 * sx, 128 * sy, 4, PIN, LV_RADIUS_CIRCLE);
      piece(map, 68 * sx, 67 * sy, 4, PIN, LV_RADIUS_CIRCLE);
      piece(map, 52 * sx, 52 * sy, 4, PIN, LV_RADIUS_CIRCLE);
    }
  }

  // Match loaders on the walls, ours (red) on the right
  for (int side : {-1, 1}) {
    const int y = static_cast<int>(std::lround(pxY(149 * CM * side))) - 6;
    makeBox(map, WALL + FIELD_PX - 4, y, 6, 12, RED_GOAL, 1);
    makeBox(map, 0, y, 6, 12, BLUE_GOAL, 1);
  }
}

void makeRow(lv_obj_t *panel, Readout &readout, const char *name, int y) {
  makeText(panel, &lv_font_montserrat_12, MUTED, name, 10, y + 3);
  readout.label = makeText(panel, &lv_font_montserrat_16, WHITE, "--", 34, y);
}

void buildPanel(lv_obj_t *screen) {
  lv_obj_t *panel =
      makeBox(screen, PANEL_X, MAP_Y, PANEL_WIDTH, PANEL_HEIGHT, PANEL, 6);

  makeText(panel, &lv_font_montserrat_12, MUTED, "AUTON", 10, 7);
  stateText = makeText(panel, &lv_font_montserrat_12, MUTED, "NOT RUN", 60, 7);
  timeText.label =
      makeText(panel, &lv_font_montserrat_14, WHITE, "--", PANEL_WIDTH - 52, 6);

  makeRow(panel, xText, "X", 28);
  makeRow(panel, yText, "Y", 48);
  makeRow(panel, headingText, "H", 68);

  makeBox(panel, 8, 94, PANEL_WIDTH - 16, 1, TRACK, 0);

  makeText(panel, &lv_font_montserrat_12, MUTED, "MCL", 10, 102);
  mclText = makeText(panel, &lv_font_montserrat_12, MUTED, "--", 44, 102);

  for (int i = 0; i < 3; i++) {
    const int x = 10 + i * SENSOR_COLUMN;
    sensorDots[i] = makeBox(panel, x, 126, 9, 9, TRACK, LV_RADIUS_CIRCLE);
    makeText(panel, &lv_font_montserrat_12, WHITE, SENSORS[i].name, x + 14,
             123);
  }

  makeText(panel, &lv_font_montserrat_12, MUTED, "Unsure", 10, 146);
  spreadText.label =
      makeText(panel, &lv_font_montserrat_12, WHITE, "--", 70, 146);
  makeText(panel, &lv_font_montserrat_12, MUTED, "Fixed", 10, 166);
  fixedXText.label =
      makeText(panel, &lv_font_montserrat_12, WHITE, "--", 70, 166);
  fixedYText.label =
      makeText(panel, &lv_font_montserrat_12, WHITE, "--", 146, 166);

  makeText(panel, &lv_font_montserrat_10, MUTED,
           "Green beam: MCL used it   Yellow: ignored\n"
           "Circle: where MCL thinks it is",
           10, 188);
  makeText(panel, &lv_font_montserrat_10, MUTED, "Tap screen for dashboard",
           10, PANEL_HEIGHT - 16);
}

// Shows a number with one decimal, only when it changed.
// plus puts a + in front of positive numbers
void showNumber(Readout &readout, const char *prefix, double value,
                const char *unit, bool plus = false) {
  const int tenths = std::isfinite(value)
                         ? static_cast<int>(std::lround(value * 10))
                         : MISSING_NUMBER;
  if (tenths == readout.shown) {
    return;
  }
  readout.shown = tenths;
  if (tenths == MISSING_NUMBER) {
    lv_label_set_text_fmt(readout.label, "%s--", prefix);
    return;
  }
  const int size = std::abs(tenths);
  const char *sign = tenths < 0 ? "-" : (plus && tenths > 0 ? "+" : "");
  lv_label_set_text_fmt(readout.label, "%s%s%d.%d%s", prefix, sign, size / 10,
                        size % 10, unit);
}

void setText(lv_obj_t *label, int &shown, int value, const char *text,
             std::uint32_t color) {
  if (value == shown) {
    return;
  }
  shown = value;
  lv_label_set_text(label, text);
  lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
}

void refreshRobot(const lemlib::Pose &pose) {
  const bool found = std::isfinite(pose.x) && std::isfinite(pose.y) &&
                     std::isfinite(pose.theta);
  show(robotLine, found);
  show(headingLine, found);
  if (!found) {
    return;
  }
  const double theta = pose.theta * DEG_TO_RAD;
  const double fx = std::sin(theta), fy = std::cos(theta); // forward
  const double rx = std::cos(theta), ry = -std::sin(theta); // right
  const double hl = ROBOT_LENGTH / 2, hw = ROBOT_WIDTH / 2;

  lv_point_precise_t corners[5];
  const double sides[4][2] = {{hl, hw}, {hl, -hw}, {-hl, -hw}, {-hl, hw}};
  for (int i = 0; i < 4; i++) {
    const double a = sides[i][0], b = sides[i][1];
    corners[i] = toPoint(pose.x + fx * a + rx * b, pose.y + fy * a + ry * b);
  }
  corners[4] = corners[0];
  updateLine(robotLine, robotPoints, corners, 5);

  const lv_point_precise_t heading[2] = {
      toPoint(pose.x, pose.y), toPoint(pose.x + fx * hl, pose.y + fy * hl)};
  updateLine(headingLine, headingPoints, heading, 2);
}

void refreshTrail(const lemlib::Pose &pose) {
  if (!std::isfinite(pose.x) || !std::isfinite(pose.y)) {
    return;
  }
  if (trailCount > 0 &&
      std::hypot(pose.x - trailX, pose.y - trailY) < TRAIL_STEP) {
    return;
  }
  if (trailCount == TRAIL_MAX) {
    // Full: keep every other point, so the whole path stays on screen
    for (int i = 0; i < TRAIL_MAX / 2; i++) {
      trailPoints[i] = trailPoints[i * 2];
    }
    trailCount = TRAIL_MAX / 2;
  }
  trailPoints[trailCount++] = toPoint(pose.x, pose.y);
  trailX = pose.x;
  trailY = pose.y;
  lv_line_set_points(trailLine, trailPoints, trailCount);
}

// Draws what each distance sensor sees, and colors its dot in the panel
void refreshBeams(const lemlib::Pose &pose, const Mcl::Status &mcl) {
  const double theta = pose.theta * DEG_TO_RAD;
  const double halfX = FIELD_WIDTH / 2, halfY = FIELD_LENGTH / 2;

  for (int i = 0; i < 3; i++) {
    const MapSensor &sensor = SENSORS[i];
    const std::int32_t mm = sensor.device->get_distance();
    const bool seen = mm != PROS_ERR && mm > 0 && mm < NO_OBJECT_MM;
    const bool used = mcl.running && (mcl.usedMask & (1 << i)) != 0;

    // Dot: green = MCL used it, yellow = sees something, grey = nothing
    const int state = mm == PROS_ERR ? 0 : (used ? 3 : (seen ? 2 : 1));
    if (state != shownSensor[i]) {
      shownSensor[i] = state;
      const std::uint32_t colors[4] = {RED, TRACK, YELLOW, GREEN};
      lv_obj_set_style_bg_color(sensorDots[i], lv_color_hex(colors[state]), 0);
    }

    show(beamLines[i], seen && std::isfinite(theta));
    if (!seen || !std::isfinite(theta)) {
      continue;
    }
    const double startX = pose.x + sensor.offset.right * std::cos(theta) +
                          sensor.offset.forward * std::sin(theta);
    const double startY = pose.y - sensor.offset.right * std::sin(theta) +
                          sensor.offset.forward * std::cos(theta);
    const double ray = theta + sensor.mountAngle * DEG_TO_RAD;
    const double length = mm / 25.4;
    const double endX =
        std::clamp(startX + std::sin(ray) * length, -halfX, halfX);
    const double endY =
        std::clamp(startY + std::cos(ray) * length, -halfY, halfY);

    lv_obj_set_style_line_color(beamLines[i],
                                lv_color_hex(used ? GREEN : YELLOW), 0);
    const lv_point_precise_t beam[2] = {toPoint(startX, startY),
                                        toPoint(endX, endY)};
    updateLine(beamLines[i], beamPoints[i], beam, 2);
  }
}

void refreshCloud(const Mcl::Status &mcl) {
  show(cloudCircle, mcl.running);
  if (!mcl.running) {
    return;
  }
  const double spread = std::max(mcl.spreadX, mcl.spreadY);
  // Twice the spread each way covers almost all of the guesses
  const int size =
      std::max(6, static_cast<int>(std::lround(4 * spread * PX_PER_INCH)));
  lv_obj_set_size(cloudCircle, size, size);
  lv_obj_set_pos(cloudCircle,
                 static_cast<int>(std::lround(pxX(mcl.x))) - size / 2,
                 static_cast<int>(std::lround(pxY(mcl.y))) - size / 2);
  const std::uint32_t color = spread <= MCL_MAX_SPREAD ? GREEN : YELLOW;
  lv_obj_set_style_border_color(cloudCircle, lv_color_hex(color), 0);
  lv_obj_set_style_bg_color(cloudCircle, lv_color_hex(color), 0);
}

void refreshPanel(const lemlib::Pose &pose, const Mcl::Status &mcl) {
  const bool active = autonActive.load();
  if (shownRuns == 0) {
    setText(stateText, shownState, 0, "NOT RUN", MUTED);
  } else if (active) {
    setText(stateText, shownState, 1, "RUNNING", GREEN);
  } else {
    setText(stateText, shownState, 2, "DONE", BLUE);
  }
  if (shownRuns > 0) {
    const std::uint32_t now = active ? pros::millis() : endMs;
    showNumber(timeText, "", (now - startMs) / 1000.0, " s");
  }

  showNumber(xText, "", pose.x * 2.54, " cm");
  showNumber(yText, "", pose.y * 2.54, " cm");
  showNumber(headingText, "",
             std::fmod(std::fmod(pose.theta, 360.0) + 360.0, 360.0),
             "\xC2\xB0");

  if (!USE_MCL) {
    setText(mclText, shownMcl, 0, "OFF (USE_MCL)", MUTED);
  } else if (!mcl.running && shownRuns > 0) {
    setText(mclText, shownMcl, 4, "off, auton over", MUTED);
  } else if (!mcl.running) {
    setText(mclText, shownMcl, 1, "waiting for auton", MUTED);
  } else if (mcl.sensorsUsed == 0) {
    setText(mclText, shownMcl, 2, "ON, no walls seen", YELLOW);
  } else {
    setText(mclText, shownMcl, 3, "ON, correcting", GREEN);
  }

  const double spread = std::max(mcl.spreadX, mcl.spreadY) * 2.54;
  showNumber(spreadText, "", mcl.running ? spread : NAN, " cm");
  // How far MCL has moved the position this run, the drift it caught
  showNumber(fixedXText, "X ", shownRuns > 0 ? mcl.fixedX * 2.54 : NAN, "",
             true);
  showNumber(fixedYText, "Y ", shownRuns > 0 ? mcl.fixedY * 2.54 : NAN, " cm",
             true);
}

void refresh(lv_timer_t *) {
  // A new auton: fresh path and timer, and bring the map up
  const int runs = autonRuns.load();
  if (runs != shownRuns) {
    shownRuns = runs;
    startMs = pros::millis();
    trailCount = 0;
    lv_line_set_points(trailLine, trailPoints, 0);
    if (lv_screen_active() == dashboardScreen) {
      lv_screen_load(mapScreen);
    }
  }
  static bool wasActive = false;
  const bool active = autonActive.load();
  if (wasActive && !active) {
    endMs = pros::millis();
  }
  wasActive = active;

  if (lv_screen_active() != mapScreen) {
    return;
  }
  const lemlib::Pose pose = chassis.getPose();
  const Mcl::Status mcl = Mcl::status();
  refreshTrail(pose);
  refreshBeams(pose, mcl);
  refreshCloud(mcl);
  refreshRobot(pose);
  refreshPanel(pose, mcl);
}

void switchPage(lv_event_t *) {
  lv_screen_load(lv_screen_active() == mapScreen ? dashboardScreen
                                                 : mapScreen);
}

} // namespace

void build(lv_obj_t *dashboard) {
  dashboardScreen = dashboard;
  mapScreen = lv_obj_create(nullptr);
  lv_obj_set_style_bg_color(mapScreen, lv_color_hex(BACKGROUND), 0);
  lv_obj_set_style_bg_opa(mapScreen, LV_OPA_COVER, 0);
  lv_obj_remove_flag(mapScreen, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t *map = makeBox(mapScreen, MAP_X, MAP_Y, MAP_SIZE, MAP_SIZE,
                          WALL_COLOR, 0);
  buildField(map);

  // Drawn in this order, so the robot ends up on top
  trailLine = makeLine(map, PATH, 2);
  for (lv_obj_t *&beam : beamLines) {
    beam = makeLine(map, YELLOW, 1);
    show(beam, false);
  }
  cloudCircle = makeBox(map, 0, 0, 6, 6, GREEN, LV_RADIUS_CIRCLE);
  lv_obj_set_style_bg_opa(cloudCircle, LV_OPA_30, 0);
  lv_obj_set_style_border_width(cloudCircle, 1, 0);
  show(cloudCircle, false);
  robotLine = makeLine(map, BLUE, 2);
  headingLine = makeLine(map, RED, 2);

  buildPanel(mapScreen);

  // Tap anywhere to switch pages
  lv_obj_add_flag(dashboardScreen, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_flag(mapScreen, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_event_cb(dashboardScreen, switchPage, LV_EVENT_CLICKED, nullptr);
  lv_obj_add_event_cb(mapScreen, switchPage, LV_EVENT_CLICKED, nullptr);

  lv_timer_create(refresh, REFRESH_MS, nullptr);
}

} // namespace AutoMap

namespace Interface {
void autonStarted() {
  AutoMap::autonActive = true;
  AutoMap::autonRuns++;
}

void autonEnded() { AutoMap::autonActive = false; }
} // namespace Interface
