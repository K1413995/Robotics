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
Saves tools/route_<auton>_<side>.png and prints every stop.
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


if __name__ == "__main__":
    main()
