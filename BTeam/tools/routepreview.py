"""
ROUTE PREVIEW
Draws an auton from src/auton/auton.cc on the field, the way Jerry.io shows it,
so you can check points and lines without running the robot.

It reads the moves straight out of the auton's code, then plays them back
perfectly: straight lines, exact turns, no sliding. So it shows what the code
ASKS for, not what the robot really does.
It understands numbers or constexpr names from the top of auton.cc
(pointTo(TURN_X, LOAD_Y, ...)), for loops, if blocks, and dropFrom().

Usage (from the BTeam folder):
  python tools/routepreview.py                 match auton, left side
  python tools/routepreview.py --side right    flipped for the right side
  python tools/routepreview.py --auton skills
  python tools/routepreview.py --field empty      a plain field
  python tools/routepreview.py --field override   the VEX Override field
  python tools/routepreview.py --field my.png      any Jerry.io-sized image
  python tools/routepreview.py --seen "121,-150 118,-62"
      also draws where the robot really went (from a video), in pink
Saves tools/route_<auton>_<side>.png, prints every stop, and saves
tools/route_<auton>_<side>.jerryio.txt to open at path.jerryio.com, and
tools/route_<auton>_<side>.html, a page that plays the auton step by step.
Field images are in tools/fields. The default, recf-pinnacle.png, is the RECF
Achieve Pinnacle setup diagram (manual v3.0) turned so the red side is on our
wall, cropped and scaled like a Jerry.io field. Load the same file into
Jerry.io as a custom field image, 3690 mm, to plan on it there.

Field: Jerry.io "VEX Gaming Positioning System", centimeters, (0, 0) at the
center. X+ toward our wall, Y+ to our right, heading 0 = +Y, clockwise.
Jerry.io field images cover 369 cm across, perimeter included.
"""

import argparse
import math
import re
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

# SETTINGS
START = (150.0, -150.0, 270.0)  # left side start: x, y, heading
ROBOT_LENGTH = 38.1  # cm, front to back (15 in)
ROBOT_WIDTH = 34.61  # cm, side to side (13.625 in)
FIELD_INSIDE = 140.4 * 2.54  # wall to wall, matches autonconfig.hpp
IMAGE_SPAN = 369.0  # cm across a Jerry.io field image
SIZE = 1000  # output image pixels

HERE = Path(__file__).resolve().parent
FIELDS = {"pinnacle": HERE / "fields" / "recf-pinnacle.png",
          "empty": HERE / "fields" / "empty.png",
          "override": HERE / "fields" / "vex-override.png"}
AUTON_FILE = HERE.parent / "src" / "auton" / "auton.cc"
# The Pinnacle field picture, from the public GitHub repo, for Jerry.io to load
JERRYIO_FIELD_URL = ("https://raw.githubusercontent.com/K1413995/Robotics/main/"
                     "BTeam/tools/fields/recf-pinnacle.png")
# Plain words for the auton's spots, used to name the Jerry.io paths
SPOT_WORDS = {"START_CLEAR_X": "off the wall", "SWEEP_START_X": "up beside the pins",
              "SWEEP_END_X": "sweep the pins", "drop.x": "to the goal",
              "LOAD_X": "into the loader", "TURN_X": "back to the turn spot"}

NUMBER = r"(-?\d+(?:\.\d+)?)"


def auton_body(name):
    """The code inside void <name>(Settings::Side side) { ... }."""
    text = AUTON_FILE.read_text(encoding="utf-8")
    start = text.index("void %s(" % name)
    start = text.index("{", start) + 1
    depth = 1
    for i in range(start, len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return text[start:i]
    raise ValueError("couldn't find the end of " + name)


class Spot:
    def __init__(self, x, y):
        self.x, self.y = x, y


def read_constants():
    """constexpr numbers from auton.cc, by name."""
    text = re.sub(r"//[^\n]*", "", AUTON_FILE.read_text(encoding="utf-8"))
    env = {}
    for name, expr in re.findall(r"constexpr\s+[\w:]+\s+(\w+)\s*=\s*([^;{]+);", text):
        try:
            env[name] = float(evaluate(expr, env))
        except Exception:
            pass  # not a plain number, like LiftConfig::MIN_ANGLE
    return env


def evaluate(expr, env):
    expr = re.sub(r"(\d)f\b", r"\1", expr.strip())
    expr = expr.replace("&&", " and ").replace("||", " or ")
    expr = re.sub(r"!(?!=)", " not ", expr)
    return eval(expr, {"__builtins__": {}}, env)


def split_args(args):
    """Top level comma split, leaving out {...} move styles."""
    parts, depth, current = [], 0, ""
    for ch in args:
        if ch in "({":
            depth += 1
        elif ch in ")}":
            depth -= 1
        if ch == "," and depth == 0:
            parts.append(current)
            current = ""
        else:
            current += ch
    parts.append(current)
    return [p for p in parts if p.strip() and "{" not in p]


def matching(text, i, open_ch, close_ch):
    """Index just past the bracket that closes the one at text[i]."""
    depth = 0
    for j in range(i, len(text)):
        if text[j] == open_ch:
            depth += 1
        elif text[j] == close_ch:
            depth -= 1
            if depth == 0:
                return j + 1
    raise ValueError("unmatched " + open_ch)


MOVES = ("pointTo", "moveTo", "turnTo", "facePoint", "straightToY", "driveStraight")


def read_moves(body, env=None, moves=None):
    """Each move in order, as (kind, numbers, backwards, line of code).
    Every if block counts as taken, except where its condition can be worked
    out from loop counters (like if (stack > 0)). One line ifs like
    if (!finished()) return; are skipped."""
    env = dict(read_constants()) if env is None else env
    moves = [] if moves is None else moves
    text = re.sub(r"//[^\n]*", "", body)
    i = 0
    while i < len(text):
        if text[i].isspace():
            i += 1
            continue
        loop = re.match(r"for\s*\(", text[i:])
        branch = re.match(r"if\s*\(", text[i:])
        if loop or branch:
            open_at = text.index("(", i)
            close_at = matching(text, open_at, "(", ")")
            header = text[open_at + 1:close_at - 1]
            rest = close_at + len(text[close_at:]) - len(text[close_at:].lstrip())
            if text[rest] != "{":
                i = text.index(";", rest) + 1  # one line if, like ... return;
                continue
            end = matching(text, rest, "{", "}")
            inner = text[rest + 1:end - 1]
            if loop:
                m = re.match(r"\s*int\s+(\w+)\s*=\s*([^;]+);\s*\w+\s*(<=|<)\s*([^;]+);", header)
                name, first = m.group(1), int(evaluate(m.group(2), env))
                last = int(evaluate(m.group(4), env)) - (1 if m.group(3) == "<" else 0)
                for value in range(first, last + 1):
                    env[name] = value
                    read_moves(inner, env, moves)
            else:
                try:
                    taken = bool(evaluate(header, env))
                except Exception:
                    taken = True
                if taken:
                    read_moves(inner, env, moves)
            i = end
            continue
        end = text.find(";", i)
        if end < 0:
            break
        statement = text[i:end].strip()
        i = end + 1
        spot = re.match(r"(?:const\s+)?Spot\s+(\w+)\s*=\s*dropFrom\((.*)\)$", statement, re.S)
        if spot:
            fx, fy = (evaluate(a, env) for a in split_args(spot.group(2)))
            dx, dy = env["GOAL_X"] - fx, env["GOAL_Y"] - fy
            length = math.hypot(dx, dy)
            env[spot.group(1)] = Spot(env["GOAL_X"] - dx / length * env["PIN_AHEAD"],
                                      env["GOAL_Y"] - dy / length * env["PIN_AHEAD"])
            continue
        call = re.match(r"(\w+)\s*\((.*)\)$", statement, re.S)
        if call and call.group(1) in MOVES:
            args = call.group(2)
            numbers = []
            for a in split_args(args):
                try:
                    numbers.append(float(evaluate(a, env)))
                except Exception:
                    break
            backwards = "BACK" in args or "forwards = false" in args
            moves.append((call.group(1), numbers, backwards, " ".join(statement.split())))
    return moves


def facing(x, y, tx, ty, backwards):
    heading = math.degrees(math.atan2(tx - x, ty - y)) % 360
    return (heading + 180) % 360 if backwards else heading


def play(moves, right):
    """Every stop as (x, y, heading, description), on the chosen side."""
    flip = -1 if right else 1

    def side_heading(h):
        return (540 - h) % 360 if right else h

    x, y, heading = START[0], START[1] * flip, side_heading(START[2])
    stops = [(x, y, heading, "start")]
    for kind, n, backwards, line in moves:
        if kind == "pointTo":
            tx, ty = n[0], n[1] * flip
            if math.hypot(tx - x, ty - y) > 0.01:
                heading = facing(x, y, tx, ty, backwards)
            x, y = tx, ty
        elif kind == "moveTo":
            x, y, heading = n[0], n[1] * flip, side_heading(n[2])
        elif kind == "turnTo":
            heading = side_heading(n[0])
        elif kind == "facePoint":
            heading = facing(x, y, n[0], n[1] * flip, False)
        elif kind == "straightToY":
            along = math.cos(math.radians(heading))
            if abs(along) >= 0.1:
                distance = (n[0] * flip - y) / along
                x += distance * math.sin(math.radians(heading))
                y = n[0] * flip
        elif kind == "driveStraight":
            x += n[0] * math.sin(math.radians(heading))
            y += n[0] * math.cos(math.radians(heading))
        stops.append((x, y, heading, line))
    return stops


def draw(stops, field_image, out_path, seen=()):
    scale = SIZE / IMAGE_SPAN

    def px(x, y):
        return (SIZE / 2 + x * scale, SIZE / 2 - y * scale)

    field_image = FIELDS.get(field_image, field_image)
    if field_image and Path(field_image).exists():
        image = Image.open(field_image).convert("RGB").resize((SIZE, SIZE))
    else:
        image = Image.new("RGB", (SIZE, SIZE), (60, 60, 60))
        grid = ImageDraw.Draw(image)
        half = FIELD_INSIDE / 2
        tile = FIELD_INSIDE / 6
        for i in range(7):  # 6 x 6 tiles
            v = -half + i * tile
            grid.line([px(v, -half), px(v, half)], fill=(90, 90, 90), width=1)
            grid.line([px(-half, v), px(half, v)], fill=(90, 90, 90), width=1)
        grid.rectangle([px(-half, half), px(half, -half)], outline=(230, 230, 230), width=4)
        grid.text(px(half - 40, 8), "OUR WALL", fill=(230, 230, 230))
    pen = ImageDraw.Draw(image)
    font = ImageFont.load_default()

    # Coordinate marks every 50 cm, to read positions off the picture
    for v in range(-150, 151, 50):
        gx, _ = px(v, 0)
        _, gy = px(0, v)
        pen.line([(gx, 0), (gx, 8)], fill=(255, 255, 255), width=2)
        pen.text((gx + 3, 10), "x%d" % v, fill=(255, 255, 255), font=font)
        pen.line([(0, gy), (8, gy)], fill=(255, 255, 255), width=2)
        pen.text((10, gy - 6), "y%d" % v, fill=(255, 255, 255), font=font)

    for (x0, y0, _, _), (x1, y1, _, _) in zip(stops, stops[1:]):
        pen.line([px(x0, y0), px(x1, y1)], fill=(255, 215, 0), width=3)

    for i, (x, y, heading, _) in enumerate(stops):
        rad = math.radians(heading)
        fx, fy = math.sin(rad), math.cos(rad)  # forward
        rx, ry = math.cos(rad), -math.sin(rad)  # right
        hl, hw = ROBOT_LENGTH / 2, ROBOT_WIDTH / 2
        corners = [
            (x + fx * a + rx * b, y + fy * a + ry * b)
            for a, b in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))
        ]
        pen.polygon([px(*c) for c in corners], outline=(0, 200, 255))
        pen.line([px(x, y), px(x + fx * hl, y + fy * hl)], fill=(255, 60, 60), width=3)
        cx, cy = px(x, y)
        pen.text((cx + 4, cy + 4), str(i), fill=(255, 255, 255), font=font)

    # Where the robot really went
    seen_px = [px(x, y) for x, y in seen]
    if len(seen_px) > 1:
        pen.line(seen_px, fill=(255, 80, 200), width=3)
    for i, (cx, cy) in enumerate(seen_px):
        pen.ellipse([cx - 5, cy - 5, cx + 5, cy + 5], outline=(255, 80, 200), width=2)
        pen.text((cx + 6, cy - 14), "s%d" % i, fill=(255, 80, 200), font=font)

    image.save(out_path)


def write_jerryio(stops, out_path, title):
    """Saves the route as a Jerry.io path file (open it at path.jerryio.com).

    Every straight drive becomes its own path, broken at each turn in place,
    so the robot Jerry.io draws faces the right way on every leg.
    Uses Jerry.io's standard "path.jerryio v0.1" format (the Move-to-Point one
    is experimental and missing from the public site), with straight segments.
    """
    import hashlib
    import json

    counter = [0]

    def uid():
        counter[0] += 1
        return "rp%08d" % counter[0]

    def end_control(x, y, heading):
        return {"__type": "end-point", "uid": uid(), "lock": False, "visible": True,
                "x": round(x, 2), "y": round(y, 2), "heading": round(heading, 2) % 360}

    legs = []
    leg = [list(stops[0][:3])]
    name = None
    for (px_, py_, _, _), (x, y, heading, line) in zip(stops, stops[1:]):
        if math.hypot(x - px_, y - py_) < 0.01:  # turned in place: new leg
            if len(leg) > 1:
                legs.append((name, leg))
            leg, name = [[x, y, heading]], None
            continue
        if len(leg) == 1:
            leg[0][2] = heading  # it drives the whole leg at this heading
        words = line
        for spot, word in SPOT_WORDS.items():
            if "(" + spot in line:
                words = word
        name = words if name is None else name + ", " + words
        leg.append([x, y, heading])
    if len(leg) > 1:
        legs.append((name, leg))

    PATH_CONFIG = {
        "speedLimit": {"minLimit": {"value": 0, "label": "0"}, "maxLimit": {"value": 600, "label": "600"},
                       "step": 1, "from": 40, "to": 120},
        "bentRateApplicableRange": {"minLimit": {"value": 0, "label": "0"}, "maxLimit": {"value": 1, "label": "1"},
                                    "step": 0.001, "from": 0, "to": 0.1},
    }
    paths = []
    drawn = set()
    for i, (name, points) in enumerate(legs, 1):
        segments = [{"controls": [end_control(*a), end_control(*b)],
                     "speedProfiles": [], "lookaheadKeyframes": [], "uid": uid()}
                    for a, b in zip(points, points[1:])]
        # A leg that repeats an earlier one exactly (the later stacks) starts
        # hidden, so the lines don't pile up; tick it in Jerry.io to see it
        key = tuple((round(x), round(y)) for x, y, _ in points)
        repeat = key in drawn
        drawn.add(key)
        paths.append({"segments": segments, "pc": PATH_CONFIG,
                      "name": "%02d %s%s" % (i, name, " (same as before)" if repeat else ""),
                      "uid": uid(), "lock": False, "visible": not repeat})

    data = {
        "appVersion": "0.10.0",  # oldest that has coordinateSystem; Jerry.io upgrades it
        "format": "path.jerryio v0.1",
        "gc": {
            "robotWidth": ROBOT_WIDTH, "robotHeight": ROBOT_LENGTH,
            "robotIsHolonomic": True,  # so the robot box follows each point's heading (backing up shows right)
            "showRobot": True,
            "uol": 1, "pointDensity": 2, "controlMagnetDistance": 5,
            # Jerry.io checks this signature: sha256 of "<height mm> <url>"
            "fieldImage": {"displayName": "RECF Pinnacle (BTeam)",
                           "signature": hashlib.sha256(("3690 " + JERRYIO_FIELD_URL).encode()).hexdigest(),
                           "origin": {"__type": "external", "heightInMM": 3690,
                                      "location": JERRYIO_FIELD_URL}},
            "coordinateSystem": "VEX Gaming Positioning System",
        },
        "paths": paths,
    }
    text = ("// %s, made by tools/routepreview.py from src/auton/auton.cc\n"
            "// Open at path.jerryio.com (File > Open, or drag it onto the page).\n\n"
            "#PATH.JERRYIO-DATA %s\n") % (title, json.dumps(data, separators=(",", ":")))
    out_path.write_text(text, encoding="utf-8")


PLAYER_PAGE = r"""<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>__TITLE__</title>
<style>
  html, body { margin: 0; height: 100%; overflow: hidden; }
  body { background: #1e1e1e; color: #ddd; font: 14px system-ui, sans-serif; display: flex; gap: 14px; padding: 10px; box-sizing: border-box; }
  #left { display: flex; flex-direction: column; gap: 8px; min-width: 0; }
  canvas { background: #333; border-radius: 6px; display: block; }
  .bar { display: flex; gap: 6px; align-items: center; flex-wrap: wrap; }
  button, select { background: #3a3a3a; color: #eee; border: 1px solid #555; border-radius: 4px; padding: 5px 10px; cursor: pointer; font-size: 14px; }
  button:hover { background: #4a4a4a; }
  #scrub { flex: 1; min-width: 150px; }
  #steps { position: relative; flex: 1; min-width: 260px; overflow-y: auto; }
  .step { padding: 3px 8px; border-radius: 4px; cursor: pointer; font-family: Consolas, monospace; font-size: 12px; white-space: pre; }
  .step:hover { background: #2c2c2c; }
  .step.now { background: #2d4f7c; color: #fff; }
  .note { color: #999; font-size: 12px; max-width: 760px; }
</style></head><body>
<div id="left">
  <div class="bar">
    <button id="play">Play</button>
    <button id="back">&#9664; Step</button>
    <button id="next">Step &#9654;</button>
    <button id="zoom">Whole field</button>
    <select id="speed"><option value="0.25">0.25x</option><option value="0.5">0.5x</option><option value="1" selected>1x</option><option value="2">2x</option></select>
    <input id="scrub" type="range" min="0" max="1000" value="0">
    <span id="clock">0.0 s</span>
  </div>
  <div id="pose"></div>
  <canvas id="field"></canvas>
  <div class="note">__TITLE__, from src/auton/auton.cc by tools/routepreview.py.
  Blue box = robot frame __WIDTH_IN__ x __LENGTH_IN__ in, red = claw (__CLAW_IN__ in out front), drawn around the tracking center.
  The two ground pins get pushed when the robot or claw touches them (a rough guess at how they slide).
  Ideal moves at __DRIVE__ cm/s and __TURN__ deg/s with no lift/claw waits, so the clock is not the real auton time.
  Space = play/pause, arrows = step.</div>
</div>
<div id="steps"></div>
<script>
const STOPS = __STOPS__;            // [x, y, heading, code line], field cm
const PINS = __PINS__;              // [x, y] ground pins that can be pushed
const DRIVE = __DRIVE__, TURN = __TURN__;
const SPAN = __SPAN__;              // cm across the field picture
const BODY_W = __WIDTH__, BODY_L = __LENGTH__, CLAW = __CLAW__, CLAW_W = __CLAW_W__;
const PIN_W = __PIN_W__, PIN_L = __PIN_L__;  // a pin lying down, long side along Y
const img = new Image(); img.src = "data:image/png;base64,__FIELD__";

// One move per stop: turn to face the line first, then drive straight
function turnDiff(a, b) { return ((b - a + 540) % 360) - 180; }
const moves = []; let total = 0;
for (let i = 1; i < STOPS.length; i++) {
  const [x0, y0, h0] = STOPS[i - 1], [x1, y1, h1] = STOPS[i];
  const dist = Math.hypot(x1 - x0, y1 - y0), turn = Math.abs(turnDiff(h0, h1));
  const tTurn = turn / TURN, time = Math.max(tTurn + dist / DRIVE, 0.05);
  moves.push({ start: total, time, tTurn, from: STOPS[i - 1], to: STOPS[i] });
  total += time;
}

function poseAt(t) {
  for (let i = 0; i < moves.length; i++) {
    const m = moves[i];
    if (t <= m.start + m.time || i === moves.length - 1) {
      const u = Math.min(Math.max(t - m.start, 0), m.time);
      const [x0, y0, h0] = m.from, [x1, y1, h1] = m.to;
      const turnPart = m.tTurn > 0 ? Math.min(u / m.tTurn, 1) : 1;
      const drivePart = m.time - m.tTurn > 0 ? Math.max(0, (u - m.tTurn) / (m.time - m.tTurn)) : 1;
      return { i, x: x0 + (x1 - x0) * drivePart, y: y0 + (y1 - y0) * drivePart,
               h: (h0 + turnDiff(h0, h1) * turnPart + 360) % 360 };
    }
  }
}

// Pin pushing: each pin is 3 circles along its long side, slid (not turned)
// out of the robot's body and claw rectangles. Run once from the start and
// saved, so scrubbing back and forth always shows the same thing.
const DT = 1 / 120, R = PIN_W / 2, OFFS = [-(PIN_L / 2 - R), 0, PIN_L / 2 - R];
function pushOut(px, py, pose) {   // push vector to get a circle out of the robot
  const a = pose.h * Math.PI / 180, fx = Math.sin(a), fy = Math.cos(a), rx = Math.cos(a), ry = -Math.sin(a);
  const dx = px - pose.x, dy = py - pose.y;
  const f = dx * fx + dy * fy, r = dx * rx + dy * ry;      // forward and right of center
  let best = null;
  for (const [f0, f1, r0, r1] of [[-BODY_L / 2, BODY_L / 2, -BODY_W / 2, BODY_W / 2],
                                   [BODY_L / 2, BODY_L / 2 + CLAW, -CLAW_W / 2, CLAW_W / 2]]) {
    const cf = Math.min(Math.max(f, f0), f1), cr = Math.min(Math.max(r, r0), r1);
    let nf = f - cf, nr = r - cr, d = Math.hypot(nf, nr), depth;
    if (d > 1e-6) { if (d >= R) continue; depth = R - d; nf /= d; nr /= d; }
    else {  // center inside: leave by the nearest side
      const sides = [[f - f0, -1, 0], [f1 - f, 1, 0], [r - r0, 0, -1], [r1 - r, 0, 1]].sort((p, q) => p[0] - q[0]);
      depth = sides[0][0] + R; nf = sides[0][1]; nr = sides[0][2];
    }
    if (!best || depth > best.depth) best = { depth, nf, nr };
  }
  if (!best) return [0, 0];
  return [(best.nf * fx + best.nr * rx) * best.depth, (best.nf * fy + best.nr * ry) * best.depth];
}
const pinFrames = [];
{
  const pins = PINS.map(p => p.slice());
  for (let k = 0; k * DT <= total + DT; k++) {
    const pose = poseAt(k * DT);
    for (let pass = 0; pass < 3; pass++) {
      pins.forEach(p => {
        let push = [0, 0];
        OFFS.forEach(o => { const v = pushOut(p[0], p[1] + o, pose); if (Math.hypot(...v) > Math.hypot(...push)) push = v; });
        p[0] += push[0]; p[1] += push[1];
      });
    }
    pinFrames.push(pins.map(p => p.slice()));
  }
}
function pinsAt(t) { return pinFrames[Math.min(Math.round(t / DT), pinFrames.length - 1)]; }

// View: zoomed to the route, or the whole field
let zoomed = true;
const half = SPAN / 2, pad = 40;
const xs = STOPS.map(s => s[0]).concat(PINS.map(p => p[0])), ys = STOPS.map(s => s[1]).concat(PINS.map(p => p[1]));
const zsize = Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys)) + 2 * pad;
const clampV = v => Math.min(Math.max(v, -half), half - zsize);
const zoomView = [clampV((Math.max(...xs) + Math.min(...xs)) / 2 - zsize / 2),
                  clampV((Math.max(...ys) + Math.min(...ys)) / 2 - zsize / 2), zsize];
function view() { return zoomed ? zoomView : [-half, -half, SPAN]; }

const cv = document.getElementById("field"), ctx = cv.getContext("2d");
let cssSize = 400;
function fit() {   // biggest square that fits the window, never taller than it
  const top = cv.getBoundingClientRect().top, note = document.querySelector(".note").offsetHeight;
  cssSize = Math.max(300, Math.min(innerHeight - top - note - 24, innerWidth - 320));
  const dpr = window.devicePixelRatio || 1;
  cv.style.width = cv.style.height = cssSize + "px";
  cv.width = cv.height = Math.round(cssSize * dpr);
}
function px(x, y) { const [vx, vy, vs] = view(); const s = cv.width / vs; return [(x - vx) * s, (vy + vs - y) * s]; }

function draw(t) {
  const [vx, vy, vs] = view(), s = cv.width / vs, dpr = cv.width / cssSize;
  ctx.clearRect(0, 0, cv.width, cv.height);
  if (img.complete && img.width) {
    const k = img.width / SPAN;
    ctx.drawImage(img, (vx + half) * k, (half - vy - vs) * k, vs * k, vs * k, 0, 0, cv.width, cv.height);
  }
  // Whole planned route, faint
  ctx.lineWidth = 2 * dpr; ctx.strokeStyle = "rgba(255,255,255,0.45)"; ctx.setLineDash([6 * dpr, 6 * dpr]);
  ctx.beginPath(); STOPS.forEach((p, i) => { const [a, b] = px(p[0], p[1]); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); }); ctx.stroke();
  ctx.setLineDash([]);
  // Ground pins
  pinsAt(t).forEach((p, n) => {
    const [a, b] = px(p[0], p[1]);
    ctx.save(); ctx.translate(a, b); ctx.scale(s, s);
    ctx.fillStyle = "#f2c230"; ctx.strokeStyle = "#5a4500"; ctx.lineWidth = 1.5 / s * dpr;
    ctx.beginPath(); ctx.roundRect(-PIN_W / 2, -PIN_L / 2, PIN_W, PIN_L, PIN_W / 2); ctx.fill(); ctx.stroke();
    ctx.restore();
    const [oa, ob] = px(PINS[n][0], PINS[n][1]);
    if (Math.hypot(p[0] - PINS[n][0], p[1] - PINS[n][1]) > 2) {  // where it started
      ctx.strokeStyle = "rgba(242,194,48,0.7)"; ctx.setLineDash([3 * dpr, 3 * dpr]); ctx.lineWidth = 1.5 * dpr;
      ctx.strokeRect(oa - PIN_W / 2 * s, ob - PIN_L / 2 * s, PIN_W * s, PIN_L * s); ctx.setLineDash([]);
    }
  });
  // Driven so far, bright
  const pose = poseAt(t);
  ctx.lineWidth = 3 * dpr; ctx.strokeStyle = "#ffd23f";
  ctx.beginPath();
  for (let i = 0; i <= pose.i; i++) { const [a, b] = px(STOPS[i][0], STOPS[i][1]); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); }
  const [pa, pb] = px(pose.x, pose.y); ctx.lineTo(pa, pb); ctx.stroke();
  // Robot: body, claw out the front, heading line
  ctx.save(); ctx.translate(pa, pb); ctx.rotate(pose.h * Math.PI / 180); ctx.scale(s, s);
  ctx.fillStyle = "rgba(40,110,255,0.45)"; ctx.strokeStyle = "#9cc2ff"; ctx.lineWidth = 2 / s * dpr;
  ctx.fillRect(-BODY_W / 2, -BODY_L / 2, BODY_W, BODY_L); ctx.strokeRect(-BODY_W / 2, -BODY_L / 2, BODY_W, BODY_L);
  ctx.fillStyle = "rgba(255,70,70,0.8)"; ctx.fillRect(-CLAW_W / 2, -BODY_L / 2 - CLAW, CLAW_W, CLAW);
  ctx.strokeStyle = "#fff"; ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(0, -BODY_L / 2); ctx.stroke();
  ctx.restore();
  document.getElementById("pose").textContent =
    `x ${pose.x.toFixed(1)} cm   y ${pose.y.toFixed(1)} cm   heading ${pose.h.toFixed(1)}°   step ${pose.i + 1}/${moves.length}`;
  document.getElementById("clock").textContent = `${t.toFixed(1)} / ${total.toFixed(1)} s`;
  document.getElementById("scrub").value = Math.round(t / total * 1000);
  showStep(pose.i);
}

// Step list (scrolls only itself, never the page)
const list = document.getElementById("steps");
moves.forEach((m, i) => {
  const el = document.createElement("div"); el.className = "step";
  el.textContent = `${String(i + 1).padStart(2)}  ${m.to[3]}`;
  el.onclick = () => { stop(); setTime(m.start + m.time); };
  list.appendChild(el);
});
let shownStep = -1;
function showStep(i) {
  if (i === shownStep) return;
  if (list.children[shownStep]) list.children[shownStep].classList.remove("now");
  shownStep = i;
  const el = list.children[i]; if (!el) return;
  el.classList.add("now");
  if (el.offsetTop < list.scrollTop || el.offsetTop + el.offsetHeight > list.scrollTop + list.clientHeight)
    list.scrollTop = el.offsetTop - list.clientHeight / 3;
}

let t = 0, playing = false, last = 0;
const playBtn = document.getElementById("play");
function setTime(v) { t = Math.min(Math.max(v, 0), total); draw(t); }
function stop() { playing = false; playBtn.textContent = "Play"; }
function frame(ms) {
  if (playing) {
    t += Math.min(ms - last, 100) / 1000 * parseFloat(document.getElementById("speed").value);
    if (t >= total) { t = total; stop(); }
    setTime(t);
  }
  last = ms; requestAnimationFrame(frame);
}
function togglePlay() { if (playing) return stop(); if (t >= total) t = 0; playing = true; playBtn.textContent = "Pause"; }
function step(dir) {
  stop();
  const i = poseAt(t).i, end = j => moves[Math.max(0, Math.min(j, moves.length - 1))];
  const atEnd = Math.abs(t - (moves[i].start + moves[i].time)) < 1e-6;
  if (dir > 0) setTime(atEnd ? end(i + 1).start + end(i + 1).time : moves[i].start + moves[i].time);
  else setTime(i - 1 < 0 ? 0 : end(i - 1).start + end(i - 1).time);
}
playBtn.onclick = togglePlay;
document.getElementById("next").onclick = () => step(1);
document.getElementById("back").onclick = () => step(-1);
document.getElementById("zoom").onclick = e => { zoomed = !zoomed; e.target.textContent = zoomed ? "Whole field" : "Zoom in"; draw(t); };
document.getElementById("scrub").oninput = e => { stop(); setTime(e.target.value / 1000 * total); };
document.addEventListener("keydown", e => {
  if (e.target.tagName === "SELECT") return;
  if (e.code === "Space") { e.preventDefault(); togglePlay(); }
  if (e.code === "ArrowRight") { e.preventDefault(); step(1); }
  if (e.code === "ArrowLeft") { e.preventDefault(); step(-1); }
});
addEventListener("resize", () => { fit(); draw(t); });
img.onload = () => draw(t);
fit();
const startAt = parseFloat(new URLSearchParams(location.search).get("t"));  // page.html?t=5 opens at 5 s
setTime(isNaN(startAt) ? 0 : startAt); requestAnimationFrame(frame);
</script></body></html>
"""

DRIVE_SPEED = 120.0  # cm/s, player only (rough guess)
TURN_SPEED = 300.0  # deg/s, player only (rough guess)
CLAW_LENGTH = 7.6  # cm the claw sticks out the front (3 in)
CLAW_WIDTH = 15.0  # cm, a guess, just for the drawing and pin pushing
# The two pins lying on the ground on the left side (measured off the field
# picture): x, y of each center. Long side along Y, parallel to our wall.
GROUND_PINS = [(119.0, -109.8), (119.0, -128.2)]
PIN_WIDTH = 8.8  # cm
PIN_LENGTH = 16.2  # cm
TILE_GREY = (179, 180, 180)  # tile color in recf-pinnacle.png
TILE_LINE = (0, 0, 0)


def write_player(stops, field_image, out_path, title, right):
    """Saves a web page that plays the auton step by step on the field."""
    import base64
    import io
    import json

    flip = -1 if right else 1
    pins = [(x, y * flip) for x, y in GROUND_PINS]
    field_image = FIELDS.get(field_image, field_image)
    field = ""
    if Path(field_image).exists():
        image = Image.open(field_image).convert("RGB")
        if Path(field_image) == FIELDS["pinnacle"]:
            # Paint the picture's own ground pins out; the page draws movable ones
            k = image.size[0] / IMAGE_SPAN
            pen = ImageDraw.Draw(image)

            def ipx(x, y):
                return (image.size[0] / 2 + x * k, image.size[1] / 2 - y * k)

            for x, y in pins:
                a = ipx(x - PIN_WIDTH / 2 - 1, y + PIN_LENGTH / 2 + 1)
                b = ipx(x + PIN_WIDTH / 2 + 1, y - PIN_LENGTH / 2 - 1)
                pen.rectangle([a, b], fill=TILE_GREY)
            # put back the tile lines those patches covered
            tile = FIELD_INSIDE / 6
            for x, y in pins:
                for line_x in (-2 * tile, -tile, 0, tile, 2 * tile):
                    if abs(line_x - x) < PIN_WIDTH:
                        pen.line([ipx(line_x, y - PIN_LENGTH), ipx(line_x, y + PIN_LENGTH)], fill=TILE_LINE, width=1)
                for line_y in (-2 * tile, -tile, 0, tile, 2 * tile):
                    if abs(line_y - y) < PIN_LENGTH:
                        pen.line([ipx(x - PIN_WIDTH, line_y), ipx(x + PIN_WIDTH, line_y)], fill=TILE_LINE, width=1)
        buffer = io.BytesIO()
        image.save(buffer, "PNG")
        field = base64.b64encode(buffer.getvalue()).decode()
    data = [[round(x, 2), round(y, 2), round(h, 2), line] for x, y, h, line in stops]
    page = PLAYER_PAGE
    for key, value in {"__TITLE__": title, "__STOPS__": json.dumps(data), "__PINS__": json.dumps(pins),
                       "__DRIVE__": "%g" % DRIVE_SPEED, "__TURN__": "%g" % TURN_SPEED,
                       "__SPAN__": "%g" % IMAGE_SPAN, "__WIDTH__": "%g" % ROBOT_WIDTH,
                       "__LENGTH__": "%g" % ROBOT_LENGTH, "__CLAW__": "%g" % CLAW_LENGTH,
                       "__CLAW_W__": "%g" % CLAW_WIDTH, "__PIN_W__": "%g" % PIN_WIDTH,
                       "__PIN_L__": "%g" % PIN_LENGTH, "__WIDTH_IN__": "%.3g" % (ROBOT_WIDTH / 2.54),
                       "__LENGTH_IN__": "%.3g" % (ROBOT_LENGTH / 2.54),
                       "__CLAW_IN__": "%.2g" % (CLAW_LENGTH / 2.54), "__FIELD__": field}.items():
        page = page.replace(key, value)
    out_path.write_text(page, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--auton", default="match")
    parser.add_argument("--side", choices=("left", "right"), default="left")
    parser.add_argument("--field", default="pinnacle",
                        help="pinnacle, empty, override, or a Jerry.io-sized image (369 cm across)")
    parser.add_argument("--seen", default="",
                        help='real positions, like "121,-150 118,-62"')
    args = parser.parse_args()

    stops = play(read_moves(auton_body(args.auton)), args.side == "right")
    for i, (x, y, heading, line) in enumerate(stops):
        print("%2d  x %7.1f  y %7.1f  heading %5.1f   %s" % (i, x, y, heading, line))
    out = HERE / ("route_%s_%s.png" % (args.auton, args.side))
    seen = [tuple(float(v) for v in pair.split(",")) for pair in args.seen.split()]
    draw(stops, args.field, out, seen)
    print("saved", out)
    jerry = HERE / ("route_%s_%s.jerryio.txt" % (args.auton, args.side))
    write_jerryio(stops, jerry, "%s auton, %s side" % (args.auton, args.side))
    print("saved", jerry)
    player = HERE / ("route_%s_%s.html" % (args.auton, args.side))
    write_player(stops, args.field, player, "%s auton, %s side" % (args.auton, args.side),
                 args.side == "right")
    print("saved", player, "(open it in a browser to play the auton)")


if __name__ == "__main__":
    main()
