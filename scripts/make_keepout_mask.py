#!/usr/bin/env python3
"""Turn a saved map plus restricted-area polygons into a Nav2 keepout mask.

  scripts/make_keepout_mask.py maps/site_map.yaml "x1,y1 x2,y2 x3,y3 ..." [more polygons]
      [--out maps/site_keepout]

Polygons are in the map frame (metres), e.g. read off RViz with "Publish Point".
Writes <out>.pgm/.yaml (same size, resolution and origin as the map; black inside
the polygons) and prints the matching `config/site_overrides.yaml` snippet so the
ontology's ewhr:boundary for Maintenance_1 can be calibrated without editing OWL.
"""

import argparse
import os
import sys

import yaml
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from startover.world_model import parse_boundary, point_in_polygon  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("map_yaml")
    ap.add_argument("polygons", nargs="+")
    ap.add_argument("--out", default=None, help="output path without extension (default: <map>_keepout)")
    ap.add_argument("--area", default="Maintenance_1", help="WarehouseArea individual the first polygon calibrates")
    args = ap.parse_args()

    with open(args.map_yaml) as f:
        meta = yaml.safe_load(f)
    map_dir = os.path.dirname(os.path.abspath(args.map_yaml))
    img = Image.open(os.path.join(map_dir, meta["image"]))
    w, h = img.size
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    polys = [parse_boundary(p) for p in args.polygons]

    mask = Image.new("L", (w, h), 254)
    px = mask.load()
    for j in range(h):
        y = oy + (h - 1 - j + 0.5) * res
        for i in range(w):
            x = ox + (i + 0.5) * res
            if any(point_in_polygon(x, y, p) for p in polys):
                px[i, j] = 0

    out = args.out or os.path.splitext(os.path.abspath(args.map_yaml))[0] + "_keepout"
    mask.save(out + ".pgm")
    with open(out + ".yaml", "w") as f:
        yaml.safe_dump({
            "image": os.path.basename(out) + ".pgm", "mode": "trinary", "resolution": res,
            "origin": meta["origin"], "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25,
        }, f, sort_keys=False)
    print(f"wrote {out}.pgm / {out}.yaml")
    print("\n# config/site_overrides.yaml")
    print("overrides:")
    print(f"  {args.area}:")
    print(f"    boundary: \"{args.polygons[0]}\"")


if __name__ == "__main__":
    main()
