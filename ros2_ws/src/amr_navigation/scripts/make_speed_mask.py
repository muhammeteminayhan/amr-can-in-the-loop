#!/usr/bin/env python3
"""Speed-zone mask for Nav2's SpeedFilter, from rectangles in map coordinates.

    make_speed_mask.py maps/ward.yaml maps/speed_zones.yaml maps/speed_mask

Writes <out>.pgm and <out>.yaml on the map's grid (origin, resolution, size). A cell's
value is its zone's speed limit in percent (costmap_filter_info_server type 1, base 0,
multiplier 1); 0 means no limit. The mask uses map_server's 'scale' mode with thresholds
0 and 1, where a cell's value is rint(100 * (1 - pixel / 255)), so the pixel for a
limit v is round(255 * (1 - v / 100)).
"""

from __future__ import annotations

import sys
from pathlib import Path

import yaml


def read_pgm_size(path: Path) -> tuple[int, int]:
    data = path.read_bytes()
    tokens: list[bytes] = []
    i = 0
    while len(tokens) < 4:
        while data[i : i + 1].isspace():
            i += 1
        if data[i : i + 1] == b"#":
            i = data.index(b"\n", i) + 1
            continue
        j = i
        while not data[j : j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    if tokens[0] != b"P5":
        raise ValueError(f"{path}: not a binary PGM")
    return int(tokens[1]), int(tokens[2])


def pixel_for(limit: float) -> int:
    if not 0 <= limit <= 100:
        raise ValueError(f"limit {limit} outside [0, 100]")
    return round(255 * (1 - limit / 100))


def make_mask(map_yaml: Path, zones_yaml: Path, out: Path) -> None:
    meta = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
    width, height = read_pgm_size(map_yaml.parent / meta["image"])
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    zones = yaml.safe_load(zones_yaml.read_text(encoding="utf-8"))["zones"]
    rows = [bytearray([255]) * width for _ in range(height)]  # 0 = no limit
    for z in zones:
        x0, y0, x1, y1 = (float(v) for v in z["rect"])
        px = pixel_for(float(z["limit_percent"]))
        for r in range(height):
            y = oy + (height - 1 - r + 0.5) * res  # PGM row 0 is the top of the map
            if not y0 <= y <= y1:
                continue
            for c in range(width):
                x = ox + (c + 0.5) * res
                if x0 <= x <= x1:
                    rows[r][c] = px
    out.with_suffix(".pgm").write_bytes(
        f"P5\n# speed mask from {zones_yaml.name}\n{width} {height}\n255\n".encode()
        + b"".join(rows)
    )
    out.with_suffix(".yaml").write_text(
        yaml.safe_dump(
            {
                "image": out.with_suffix(".pgm").name,
                "mode": "scale",
                "resolution": res,
                "origin": meta["origin"],
                "negate": 0,
                "occupied_thresh": 1.0,
                "free_thresh": 0.0,
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )


def main(argv: list[str]) -> int:
    if len(argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    make_mask(Path(argv[0]), Path(argv[1]), Path(argv[2]))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
