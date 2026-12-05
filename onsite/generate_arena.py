"""Generate the onsite Nav2 practice world from the photo-based base layout."""

import argparse
from collections import deque
from math import atan2, cos, sin
from pathlib import Path
import random
import xml.etree.ElementTree as ET

import cv2
import numpy as np


PIXELS_PER_METER = 100
PLAN_MARGIN = 62
PLAN_LENGTH, PLAN_WIDTH = 9.6, 3.6
PATH_SAMPLE_PX = 5

SPAWN = (0.50, 2.40)
GOAL = (8.65, 0.65)
HOUSE_POSITIONS = {
    "reference": {},
    "center-blocked": {
        "house_green": (5.30, 1.10), "house_tan": (5.55, 2.90),
        "house_gable": (6.70, 1.72), "house_pink": (7.52, 2.60),
    },
    "exit-shift": {
        "house_green": (5.65, 2.65), "house_tan": (5.35, 0.80),
        "house_gable": (7.30, 2.46), "house_pink": (7.62, 1.36),
    },
}
HOUSE_COLORS = {
    "house_green": (134, 168, 126), "house_tan": (142, 183, 217),
    "house_gable": (144, 139, 195), "house_pink": (166, 142, 196),
}
# Surface offsets and outward normals are in the owning model's frame.
MARKERS = (
    ("curtain_side", (-2.35, -0.020), (0, -1), 0.26),
    ("curtain_side", (-0.67, -0.020), (0, -1), 0.26),
    ("approach_side", (-0.74, 0.020), (0, 1), 0.26),
    ("court_entry_baffle", (0.56, 0.020), (0, 1), 0.26),
    ("finish_spur", (0.10, -0.020), (0, -1), 0.26),
    ("court_end", (-0.72, -0.020), (0, -1), 0.27),
    ("court_side", (0.38, 0.020), (0, 1), 0.27),
    ("house_green", (0.00, -0.225), (0, -1), 0.29),
    ("house_pink", (0.00, 0.225), (0, 1), 0.29),
)
PANEL = 0.18
DICTIONARY = cv2.aruco.DICT_4X4_50


def marker_visual(link, name, center, outward, height, face_offset, width, gray):
    nx, ny = outward
    x, y = center
    visual = ET.SubElement(link, "visual", name=name)
    ET.SubElement(visual, "pose").text = (
        f"{x + nx * face_offset:.5f} {y + ny * face_offset:.5f} {height:.5f} "
        f"0 0 {atan2(nx, -ny):.6f}"
    )
    box = ET.SubElement(ET.SubElement(visual, "geometry"), "box")
    ET.SubElement(box, "size").text = f"{width:.5f} 0.00100 {width:.5f}"
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "lighting").text = "false"
    for channel in ("ambient", "diffuse", "emissive"):
        ET.SubElement(material, channel).text = f"{gray} {gray} {gray} 1"
    ET.SubElement(visual, "cast_shadows").text = "false"


def add_marker(model, center, outward, z, number):
    link = model.find("link")
    prefix = f"aruco_{number}"
    cell = PANEL / 6
    marker_visual(link, f"{prefix}_margin", center, outward, z, 0.002, PANEL + 2 * cell, 1)
    marker_visual(link, f"{prefix}_black", center, outward, z, 0.004, PANEL, 0)
    dictionary = cv2.aruco.getPredefinedDictionary(DICTIONARY)
    pixels = cv2.aruco.generateImageMarker(dictionary, number, 6)
    nx, ny = outward
    for row, col in zip(*np.where(pixels == 255)):
        horizontal = (col - 2.5) * cell
        xy = (center[0] - ny * horizontal, center[1] + nx * horizontal)
        marker_visual(link, f"{prefix}_{row}_{col}", xy, outward, z + (2.5 - row) * cell,
                      0.006, cell, 1)


def arena(layout, seed):
    tree = ET.parse(Path(__file__).with_name("practice.world"))
    world = tree.getroot().find("world")
    models = {model.get("name"): model for model in world.findall("model")}
    for name, (x, y) in HOUSE_POSITIONS[layout].items():
        models[name].find("pose").text = f"{x:g} {y:g} 0 0 0 0"
    ids = random.Random(seed).sample(range(50), len(MARKERS))
    for (name, center, normal, height), number in zip(MARKERS, ids):
        add_marker(models[name], center, normal, height, number)
    ET.indent(tree, space="  ")
    return tree, ids


def layout_image(tree):
    world = tree.getroot().find("world")
    scale = PIXELS_PER_METER
    margin = PLAN_MARGIN
    width, height = [round(size * scale) + 2 * margin for size in (PLAN_LENGTH, PLAN_WIDTH)]

    def pixel(x, y):
        return round(margin + x * scale), round(height - margin - y * scale)

    def corners(x, y, w, h, yaw):
        points = [(x + u * cos(yaw) - v * sin(yaw), y + u * sin(yaw) + v * cos(yaw))
                  for u, v in [(-w/2, -h/2), (w/2, -h/2), (w/2, h/2), (-w/2, h/2)]]
        return np.array([pixel(u, v) for u, v in points], dtype=np.int32)

    plan = np.full((height, width, 3), (236, 234, 229), dtype=np.uint8)
    occupied = np.zeros((height, width), dtype=np.uint8)
    for x, y, w, h in [(2.1, 2.4, 4.2, 2.4), (6.3, 1.8, 4.2, 3.6), (9.0, 0.66, 1.2, 1.32)]:
        cv2.fillConvexPoly(plan, corners(x, y, w, h, 0), (248, 247, 241))
    band = world.find("model[@name='court_tile_band']")
    band_x, band_y, *_ = map(float, band.findtext("pose").split())
    band_w, band_h, _ = map(float, band.findtext("link/visual/geometry/box/size").split())
    cv2.fillConvexPoly(plan, corners(band_x, band_y, band_w, band_h, 0), (191, 186, 183))
    for x in np.arange(0, PLAN_LENGTH + 0.01, 0.6):
        cv2.line(plan, pixel(x, 0), pixel(x, PLAN_WIDTH), (218, 216, 208), 1)
    for y in np.arange(0, PLAN_WIDTH + 0.01, 0.6):
        cv2.line(plan, pixel(0, y), pixel(PLAN_LENGTH, y), (218, 216, 208), 1)

    for model in world.findall("model"):
        x, y, _, _, _, yaw = map(float, model.findtext("pose").split())
        for collision in reversed(model.findall("link/collision")):
            size = collision.findtext("geometry/box/size")
            if size:
                w, h, _ = map(float, size.split())
                u, v, *_ = map(float, collision.findtext("pose").split())
                polygon = corners(x + u * cos(yaw) - v * sin(yaw), y + u * sin(yaw) + v * cos(yaw),
                                  w, h, yaw)
                if collision.get("name").startswith("base"):
                    cv2.fillConvexPoly(plan, polygon, (105, 142, 80))
                else:
                    cv2.fillConvexPoly(plan, polygon, HOUSE_COLORS.get(model.get("name"), (63, 105, 37)))
                cv2.fillConvexPoly(occupied, polygon, 255)
            else:
                radius = float(collision.findtext("geometry/cylinder/radius"))
                cv2.circle(plan, pixel(x, y), round(radius * scale), (177, 166, 130), -1)
                cv2.circle(occupied, pixel(x, y), round(radius * scale), 255, -1)

    for name, (dx, dy), (nx, ny), _ in MARKERS:
        model = world.find(f"model[@name='{name}']")
        x, y, _, _, _, yaw = map(float, model.findtext("pose").split())
        start = pixel(x + dx * cos(yaw) - dy * sin(yaw), y + dx * sin(yaw) + dy * cos(yaw))
        end = (start[0] + round(17 * (nx * cos(yaw) - ny * sin(yaw))),
               start[1] - round(17 * (nx * sin(yaw) + ny * cos(yaw))))
        cv2.arrowedLine(plan, start, end, (226, 121, 34), 2, tipLength=0.36)

    for label, point, color in [("START", SPAWN, (70, 72, 179)), ("GOAL", GOAL, (91, 87, 190))]:
        center = pixel(*point)
        cv2.circle(plan, center, 5, color, -1)
        cv2.putText(plan, label, (center[0]-19, center[1]+24), cv2.FONT_HERSHEY_SIMPLEX, .43, color, 1)
    cv2.putText(plan, "Go1 practice arena  |  grid: 0.60 m  |  arrows: camera-facing marker normals",
                (margin, 31), cv2.FONT_HERSHEY_SIMPLEX, .53, (57, 57, 57), 1, cv2.LINE_AA)
    cv2.putText(plan, "Video-based approximation  |  finish bowl is the blue-gray circle", (margin, height-21), cv2.FONT_HERSHEY_SIMPLEX,
                .45, (71, 71, 71), 1, cv2.LINE_AA)
    return plan, occupied, pixel


def has_clear_path(occupied, start, goal, radius_m=0.30):
    """Check a disk footprint on a 1 cm grid, restricted to the arena interior."""
    clearance = cv2.distanceTransform(cv2.bitwise_not(occupied), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    step = PATH_SAMPLE_PX
    top = left = PLAN_MARGIN
    right, bottom = occupied.shape[1] - left, occupied.shape[0] - top
    free = clearance[top:bottom + 1:step, left:right + 1:step] >= radius_m * PIXELS_PER_METER
    start = ((start[0] - left) // step, (start[1] - top) // step)
    goal = ((goal[0] - left) // step, (goal[1] - top) // step)
    if not free[start[1], start[0]] or not free[goal[1], goal[0]]:
        return False
    queue = deque([start])
    free[start[1], start[0]] = False
    while queue:
        x, y = queue.popleft()
        if (x, y) == goal:
            return True
        for u, v in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
            if 0 <= u < free.shape[1] and 0 <= v < free.shape[0] and free[v, u]:
                free[v, u] = False
                queue.append((u, v))
    return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--layout", choices=HOUSE_POSITIONS, default="reference")
    parser.add_argument("--seed", type=int, default=42, help="Change training marker IDs")
    parser.add_argument("--preview", type=Path)
    args = parser.parse_args()
    if args.output.suffix.lower() != ".world":
        parser.error("Choose an output path ending in .world")
    if args.preview and args.preview.suffix.lower() != ".png":
        parser.error("Choose a preview path ending in .png")
    if args.output.resolve() == Path(__file__).with_name("practice.world").resolve():
        parser.error("Choose a generated output path different from the source practice.world")
    tree, ids = arena(args.layout, args.seed)
    plan, occupied, pixel = layout_image(tree)
    if not has_clear_path(occupied, pixel(*SPAWN), pixel(*GOAL)):
        parser.error("The layout has no path for the 0.30 m clearance disk")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    tree.write(args.output, encoding="utf-8", xml_declaration=True)
    if args.preview:
        args.preview.parent.mkdir(parents=True, exist_ok=True)
        args.preview.write_bytes(cv2.imencode(".png", plan)[1].tobytes())
    print(f"{args.output}: {args.layout}, ArUco IDs {ids}, start {SPAWN}, goal {GOAL}")


if __name__ == "__main__":
    main()
