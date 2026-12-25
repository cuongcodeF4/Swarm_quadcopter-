"""Draw docs/diagrams/example-plan.svg from the real planner, for three drones.

Run from the repository root: .venv/bin/python docs/diagrams/src/example_plan.py
"""

import pathlib

from swarm_survey.config import load_survey
from swarm_survey.geometry import LocalFrame
from swarm_survey.planner import plan

ROOT = pathlib.Path(__file__).parents[3]
COLOURS = ["#0f766e", "#c2410c", "#6d28d9"]
INK, MUTED = "#1f2937", "#6b7280"

survey = load_survey(ROOT / "config/survey.example.toml")
routes = plan(survey, len(COLOURS))
frame = LocalFrame(*survey.launch)
out = []


def text(x, y, value, colour=INK, size=13, anchor="start", weight="normal"):
    out.append(f'<text x="{x:.1f}" y="{y:.1f}" fill="{colour}" font-size="{size}" '
               f'text-anchor="{anchor}" font-weight="{weight}">{value}</text>')


def line(points, colour, width=2.0, dash=""):
    path = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
    out.append(f'<polyline points="{path}" fill="none" stroke="{colour}" stroke-width="{width}" '
               f'stroke-dasharray="{dash}" stroke-linejoin="round"/>')


# Seen from above: metres to pixels, north up.
def top(point):
    x, y = frame.to_xy(*point)
    return 190 + x * 1.35, 400 - y * 1.35


text(30, 34, "Seen from above", weight="bold", size=15)
line([top(c) for c in [*survey.area, survey.area[0]]], MUTED, 1.5, "6 4")
for route, colour in zip(routes, COLOURS):
    points = [top(p) for p in route.waypoints]
    line([top(survey.launch), points[0]], colour, 1.2, "3 4")
    line([points[-1], top(survey.launch)], colour, 1.2, "3 4")
    line(points, colour, 2.5)
    out.append(f'<circle cx="{points[0][0]:.1f}" cy="{points[0][1]:.1f}" r="4.5" fill="{colour}"/>')
x, y = top(survey.launch)
out.append(f'<rect x="{x - 6:.1f}" y="{y - 6:.1f}" width="12" height="12" fill="{INK}"/>')
text(x + 14, y + 5, "launch point")

# Heights: distance is not to scale, height is.
def side(x, height):
    return x, 400 - height * 6


text(470, 34, "Heights above the launch point", weight="bold", size=15)
line([side(500, 0), side(960, 0)], MUTED, 1.5)
for index, (route, colour) in enumerate(zip(routes, COLOURS)):
    up, down = 520 + index * 12, 940 - index * 12
    first = 620 + index * 90
    low, high = route.altitude_m, route.transit_altitude_m
    line([side(up, 0), side(up, high), side(first, high), side(first, low), side(first + 60, low),
          side(first + 60, high), side(down, high), side(down, 0)], colour, 2.2)
    text(970, side(0, high)[1] + 4, f"drone {index + 1}: {high:g} m", colour, weight="bold")
text(970, side(0, survey.altitude_m)[1] + 4, f"survey: {survey.altitude_m:g} m")
text(970, side(0, 0)[1] + 4, "ground")

legend = [("solid: survey lines", 30), ("dotted: flight to and from the block", 190), ("dot: start of the block", 450)]
for label, x in legend:
    text(x, 455, label, MUTED, 12)

(ROOT / "docs/diagrams/example-plan.svg").write_text(
    '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1110 475" font-family="sans-serif">\n'
    '<rect width="1110" height="475" fill="#ffffff"/>\n' + "\n".join(out) + "\n</svg>\n"
)
for index, route in enumerate(routes):
    print(index + 1, len(route.waypoints) // 2, "lines", round(route.length_m), "m", round(route.duration_s / 60, 1), "min")
