"""Validate the visual landmarks and recorded connections beside a factory map."""

import argparse
import json
import math
from pathlib import Path


def text(value):
    return isinstance(value, str) and bool(value.strip())


def read_visual_map(path):
    path = Path(path).resolve()
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    expected = json.loads((path.parent / "expected-map.json").read_text(encoding="utf-8-sig"))
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise ValueError("unsupported visual map version")
    if not text(data["map_id"]) or data["map_id"] != expected["map_id"] or expected["frame_id"] != "map":
        raise ValueError("visual map must match the factory map ID and map frame")
    if data["building"] is not None and not text(data["building"]):
        raise ValueError("building must be a name or null")
    if data["floor"] is not None and type(data["floor"]) is not int:
        raise ValueError("floor must be an integer or null")
    if not isinstance(data["landmarks"], list) or not isinstance(data["connections"], list):
        raise ValueError("landmarks and connections must be lists")
    if data["landmarks"] and (data["building"] is None or data["floor"] is None):
        raise ValueError("assign the actual building and floor before adding landmarks")

    ids = set()
    for landmark in data["landmarks"]:
        label = landmark["id"]
        if not text(label) or label in ids:
            raise ValueError("landmark IDs must be nonempty and unique within this map")
        ids.add(label)
        image_path = Path(landmark["image"])
        image = (path.parent / image_path).resolve()
        if (image_path.is_absolute() or not image.is_relative_to(path.parent)
                or image.suffix.lower() not in (".jpg", ".jpeg", ".png") or not image.is_file()):
            raise ValueError(f"{label} requires an existing JPG or PNG inside its map directory")
        pose = landmark["pose"]
        if not all(type(pose[k]) in (int, float) and math.isfinite(pose[k]) for k in ("x_m", "y_m", "yaw_rad")):
            raise ValueError(f"{label} requires finite map position and heading")

    directions = set()
    for link in data["connections"]:
        start, end = link["from"], link["to"]
        if not text(start) or not text(end) or start == end or start not in ids or end not in ids:
            raise ValueError("connection must join two distinct existing landmarks on this map")
        if type(link["bidirectional"]) is not bool:
            raise ValueError("bidirectional must be a boolean")
        if link["evidence_ref"] is not None and not text(link["evidence_ref"]):
            raise ValueError("evidence_ref must identify a record or be null")
        arcs = {(start, end), (end, start)} if link["bidirectional"] else {(start, end)}
        if arcs & directions:
            raise ValueError("duplicate connection direction")
        directions.update(arcs)
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("visual_map", type=Path)
    args = parser.parse_args()
    try:
        data = read_visual_map(args.visual_map)
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.exit(1, f"Visual map validation failed: {error}\n")
    print(json.dumps({"status": "format_valid", "map_id": data["map_id"],
                      "landmark_count": len(data["landmarks"]), "connection_count": len(data["connections"])},
                     ensure_ascii=False))


if __name__ == "__main__":
    main()
