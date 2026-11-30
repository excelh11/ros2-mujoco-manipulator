#!/usr/bin/env python3
"""Render the static geometry of the warehouse scene into a Nav2 occupancy map.

The map is produced from the MJCF scene itself, so it always matches the world that the
simulation loads: walls, tables, the partition and the fixed obstacles are rasterised, while
bodies that carry a free joint (the robot base and the loose boxes) are skipped because they
move.

Usage:
    python3 scripts/generate_map.py \
        --scene ../mm_description/mjcf/warehouse_scene.xml \
        --image maps/warehouse_map.pgm \
        --yaml maps/warehouse_map.yaml

The output uses the Nav2 map conventions: a PGM image whose first row is the top of the map,
0.05 m cells, and a yaml file with origin (x, y, yaw) of the lower left corner.
"""

import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path

RESOLUTION = 0.05
MIN_X = -1.7
MAX_X = 7.7
MIN_Y = -4.2
MAX_Y = 4.2

OCCUPIED = 0
FREE = 254
UNKNOWN = 205

# Height band that a 2D laser scanner at lidar height would see.
SCAN_MIN_Z = 0.02
SCAN_MAX_Z = 1.10


def parse_scene(scene_path: Path):
    """Return the static 2D footprints (cuboids and cylinders) of the scene."""
    root = ET.parse(scene_path).getroot()
    worldbody = root.find("worldbody")
    if worldbody is None:
        raise SystemExit(f"{scene_path} has no worldbody element")

    footprints = []

    def visit(element):
        for child in element:
            if child.tag == "geom":
                footprint = geometry_footprint(child)
                if footprint is not None:
                    footprints.append(footprint)
            elif child.tag == "body":
                # A body with a free joint is dynamic: the robot base, boxes and crates.
                if child.find("freejoint") is not None:
                    continue
                if child.find("joint") is not None:
                    continue
                visit(child)

    visit(worldbody)
    return footprints


def float_attr(element, name, default):
    value = element.get(name)
    if value is None:
        return default
    return [float(part) for part in value.split()]


def geometry_footprint(geom):
    pos = float_attr(geom, "pos", [0.0, 0.0, 0.0])
    while len(pos) < 3:
        pos.append(0.0)
    size = float_attr(geom, "size", [])
    geom_type = geom.get("type", "mesh")

    if geom_type == "plane":
        return None
    if geom_type == "box" and len(size) >= 3:
        z_low, z_high = pos[2] - size[2], pos[2] + size[2]
        if z_high < SCAN_MIN_Z or z_low > SCAN_MAX_Z:
            return None
        return ("box", pos[0], pos[1], size[0], size[1])
    if geom_type == "cylinder" and len(size) >= 2:
        z_low, z_high = pos[2] - size[1], pos[2] + size[1]
        if z_high < SCAN_MIN_Z or z_low > SCAN_MAX_Z:
            return None
        return ("cylinder", pos[0], pos[1], size[0], 0.0)
    if geom_type == "capsule" and len(size) >= 2:
        return None
    return None


def rasterise(footprints, width, height):
    grid = [[FREE for _ in range(width)] for _ in range(height)]
    for x in range(width):
        for y in range(height):
            world_x = MIN_X + (x + 0.5) * RESOLUTION
            world_y = MIN_Y + (y + 0.5) * RESOLUTION
            outside = (
                world_x < MIN_X + 0.05
                or world_x > MAX_X - 0.05
                or world_y < MIN_Y + 0.05
                or world_y > MAX_Y - 0.05
            )
            if outside:
                grid[y][x] = UNKNOWN
                continue
            for footprint in footprints:
                kind, cx, cy, a, b = footprint
                if kind == "box":
                    if abs(world_x - cx) <= a and abs(world_y - cy) <= b:
                        grid[y][x] = OCCUPIED
                        break
                else:
                    if math.hypot(world_x - cx, world_y - cy) <= a:
                        grid[y][x] = OCCUPIED
                        break
    return grid


def write_pgm(path: Path, grid, width, height):
    path.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    for y in range(height - 1, -1, -1):
        rows.append(bytes(grid[y]))
    data = b"P5\n# warehouse map generated from warehouse_scene.xml\n%d %d\n255\n" % (
        width,
        height,
    ) + b"".join(rows)
    path.write_bytes(data)


def write_yaml(path: Path, image_name: str):
    text = (
        "image: {image}\n"
        "resolution: {resolution}\n"
        "origin: [{x}, {y}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.25\n"
        "mode: trinary\n"
    ).format(
        image=image_name,
        resolution=RESOLUTION,
        x=MIN_X,
        y=MIN_Y,
    )
    path.write_text(text)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", required=True, type=Path)
    parser.add_argument("--image", required=True, type=Path)
    parser.add_argument("--yaml", required=True, type=Path)
    args = parser.parse_args()

    footprints = parse_scene(args.scene)
    width = int(round((MAX_X - MIN_X) / RESOLUTION))
    height = int(round((MAX_Y - MIN_Y) / RESOLUTION))
    grid = rasterise(footprints, width, height)
    write_pgm(args.image, grid, width, height)
    write_yaml(args.yaml, args.image.name)

    occupied = sum(row.count(OCCUPIED) for row in grid)
    print(
        f"wrote {args.image} ({width}x{height}, {occupied} occupied cells) "
        f"and {args.yaml} from {len(footprints)} static geoms"
    )


if __name__ == "__main__":
    main()
