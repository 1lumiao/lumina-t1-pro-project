"""Convert an archived factory RGB/XYZ capture into a local GSAM replay case."""

import argparse
import hashlib
import io
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lumina.t1_rgbd import freeze_factory_rgbd


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, help="capture JSON next to the raw NPZ")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if not output.is_relative_to((ROOT / "runs").resolve()):
        parser.error("output must be a new subdirectory of runs")
    output.mkdir(parents=True, exist_ok=False)
    receipt = {"status": "rejected", "robot_connected": False}
    try:
        capture_path = args.capture.resolve()
        raw = capture_path.read_bytes()
        (output / "capture.json").write_bytes(raw)
        receipt["capture_sha256"] = hashlib.sha256(raw).hexdigest()
        capture = json.loads(raw)
        if type(capture["schema_version"]) is not int or capture["schema_version"] != 1:
            raise ValueError("unsupported capture schema")
        if not isinstance(capture["task"], str) or not capture["task"].strip() or type(capture["floor"]) is not int:
            raise ValueError("capture requires a task and current integer floor")
        if not isinstance(capture["sample_origin"], str) or not capture["sample_origin"].strip():
            raise ValueError("capture must declare sample_origin")
        source = (capture_path.parent / capture["file"]).resolve()
        if not source.is_relative_to(capture_path.parent):
            raise ValueError("raw capture must stay inside the capture directory")
        binary = source.read_bytes()
        receipt.update(raw_file=str(source), raw_sha256=hashlib.sha256(binary).hexdigest())
        arrays = freeze_factory_rgbd(io.BytesIO(binary), capture)
        npz = output / "observation.npz"
        np.savez_compressed(npz, **arrays)
        fields = {key: capture[key] for key in ("rgb_ns", "transform_ns", "rgb_optical_frame",
                                               "transform_source_frame", "transform_target_frame",
                                               "base_frame", "clock_domain")}
        fields.update(file=npz.name, depth_ns=capture["cloud_ns"], depth_optical_frame=capture["rgb_optical_frame"],
                      segmentation="scene")
        case = {"schema_version": 1, "sample_origin": capture["sample_origin"], "task": capture["task"],
                "floor": capture["floor"], "step": 0, "max_skew_ns": capture["max_skew_ns"], "observation": fields}
        (output / "case.json").write_text(json.dumps(case, ensure_ascii=False, indent=2), encoding="utf-8")
        receipt.update(status="frozen", case="case.json", observation_sha256=hashlib.sha256(npz.read_bytes()).hexdigest(),
                       measured_depth_pixels=int(np.count_nonzero(np.isfinite(arrays["depth_m"]))))
    except (KeyError, TypeError, ValueError, OSError) as error:
        receipt["error"] = str(error)
    (output / "result.json").write_text(json.dumps(receipt, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(receipt, ensure_ascii=False))
    return 0 if receipt["status"] == "frozen" else 1


if __name__ == "__main__":
    raise SystemExit(main())
