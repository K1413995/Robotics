#pragma once

#include "liblvgl/lvgl.h"

// AUTON MAP
// A second brain screen page: the field from above with the robot on it.
// It opens by itself when an auton starts and stays up after it ends, so you
// can see where the robot finished. Tap the screen to switch between the map
// and the dashboard.
namespace AutoMap {
// interface.cc calls this once, on the display task, after building the
// dashboard page
void build(lv_obj_t *dashboard);
} // namespace AutoMap
