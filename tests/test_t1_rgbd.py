import hashlib
import json
import struct
import subprocess
import sys
import unittest
from pathlib import Path
from uuid import uuid4

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lumina.observation import Observation
from lumina.t1_rgbd import decode_image, decode_xyz, freeze_factory_rgbd, optical_point_at_pixel


def make_capture(folder):
    folder.mkdir(parents=True)
    capture = {
        "schema_version": 1, "file": "raw.npz", "sample_origin": "synthetic projection test",
        "task": "Find the object.", "floor": 1, "max_skew_ns": 10,
        "rgb_ns": 100, "cloud_ns": 104, "cloud_transform_ns": 104, "transform_ns": 100,
        "clock_domain": "fixture", "rgb_optical_frame": "camera_optical", "cloud_frame": "factory_cloud",
        "base_frame": "base_link", "transform_source_frame": "camera_optical",
        "transform_target_frame": "base_link", "cloud_transform_source_frame": "factory_cloud",
        "cloud_transform_target_frame": "camera_optical", "calibration_image_wh": [80, 64],
        "image_processing": "factory_rectified", "calibration_source": "fixture",
    }
    rgb = np.zeros((64, 80, 3), dtype=np.uint8)
    rgb[32, 40] = [200, 20, 10]
    # In optical coordinates, the first two points hit the same pixel. Their range differs.
    cloud = np.array([[-0.5, 0, 2.5], [-0.5, 0, 1.25], [-0.25, 0.25, 1.0],
                      [0, 0, 0], [np.nan, 0, 1], [1, 0, -1], [100, 100, 1]])
    optical = np.eye(4)
    optical[0, 3] = 0.5
    base = np.array([[0., 0., 1., 0.1], [-1., 0., 0., 0.], [0., -1., 0., 0.7], [0., 0., 0., 1.]])
    np.savez_compressed(folder / capture["file"], rgb=rgb, cloud_xyz_m=cloud,
                        intrinsics=np.array([[40., 0., 40.], [0., 40., 32.], [0., 0., 1.]]),
                        optical_from_cloud=optical, base_from_optical=base)
    (folder / "capture.json").write_text(json.dumps(capture, indent=2), encoding="utf-8")
    return capture


class FreezeFactoryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = ROOT / "runs" / "test_factory_freeze" / uuid4().hex
        cls.capture = make_capture(cls.folder / "raw")

    def test_factory_frame_is_consumed_by_normal_observation_loader(self):
        folder = self.folder / "frozen"
        process = subprocess.run([sys.executable, str(ROOT / "tools/freeze_t1_rgbd.py"),
                                  str(self.folder / "raw/capture.json"), "--output", str(folder)],
                                 cwd=ROOT, capture_output=True, text=True, timeout=30)
        self.assertEqual(process.returncode, 0, process.stdout + process.stderr)
        case = json.loads((folder / "case.json").read_bytes())
        spec = case["observation"]
        self.assertEqual(spec["depth_ns"], self.capture["cloud_ns"])
        self.assertEqual(spec["depth_optical_frame"], self.capture["rgb_optical_frame"])
        mask = np.zeros((64, 80), dtype=np.uint8)
        mask[32, 40] = 1
        obs = Observation.load(folder / spec["file"], spec, case["max_skew_ns"], segment=lambda rgb: mask)
        self.assertEqual(np.isfinite(obs.depth_m).sum(), 2)
        self.assertEqual(obs.depth_m[32, 40], 1.25)
        self.assertEqual(obs.depth_m[42, 50], 1.0)
        self.assertAlmostEqual(obs.distances[1], 1.35)
        np.testing.assert_array_equal(obs.rgb[32, 40], [200, 20, 10])

    def test_rejects_stale_or_inconsistent_calibration(self):
        for changes, reason in [
            ({"cloud_transform_ns": 120}, "skew limit"),
            ({"cloud_transform_source_frame": "another_camera"}, "frames do not match"),
            ({"calibration_image_wh": [64, 80]}, "resolution"),
            ({"image_processing": "raw_fisheye"}, "rectified RGB"),
        ]:
            with self.subTest(changes=changes), self.assertRaisesRegex(ValueError, reason):
                freeze_factory_rgbd(self.folder / "raw/raw.npz", {**self.capture, **changes})

    def test_raw_image_and_cloud_decoding_respect_declared_layout(self):
        image = {"height": 32, "width": 32, "step": 100, "encoding": "8UC3"}
        pixels = bytearray(32 * 100)
        pixels[100:103] = bytes((10, 20, 200))
        with self.assertRaisesRegex(ValueError, "explicit channel order"):
            decode_image(pixels, image)
        np.testing.assert_array_equal(decode_image(pixels, image, "bgr")[1, 0], [200, 20, 10])

        cloud = {"height": 2, "width": 1, "row_step": 20, "point_step": 16, "is_bigendian": True,
                 "fields": [{"name": name, "offset": offset, "datatype": 7, "count": 1}
                            for name, offset in zip(("x", "y", "z"), (0, 4, 8))]}
        payload = bytearray(40)
        struct.pack_into(">fff", payload, 0, 1, 2, 3)
        struct.pack_into(">fff", payload, 20, 4, 5, 6)
        np.testing.assert_array_equal(decode_xyz(payload, cloud), [[1, 2, 3], [4, 5, 6]])

    def test_target_pixel_requires_a_single_raw_cloud_point(self):
        k = np.array([[32., 0., 16.], [0., 32., 16.], [0., 0., 1.]])
        cloud = np.array([[np.nan, 0, 1], [-.18, -.12, 1], [0, 0, 1], [0, 0, 2]])
        point, index = optical_point_at_pixel(cloud, k, 32, 32, 10, 12)
        self.assertEqual(index, 1)
        np.testing.assert_array_equal(point, cloud[1])
        for x, y, count in ((0, 0, 0), (16, 16, 2)):
            with self.subTest(x=x, y=y), self.assertRaisesRegex(ValueError, f"has {count} projected cloud points"):
                optical_point_at_pixel(cloud, k, 32, 32, x, y)

    def test_target_tool_maps_rotated_pixel_and_checks_archive(self):
        archive = self.folder / "target_raw"
        archive.mkdir()
        frame = {"frame": "head_stereo_right", "stamp_ns": 100}
        capture = {"status": "paired_without_tf",
                   "image": {**frame, "width": 32, "height": 32, "encoding": "rgb8", "step": 96},
                   "cloud": {**frame, "width": 1, "height": 1, "point_step": 12, "row_step": 12,
                             "is_bigendian": False, "fields": [
                                 {"name": name, "offset": offset, "datatype": 7, "count": 1}
                                 for name, offset in zip(("x", "y", "z"), (0, 4, 8))]}}
        payloads = {"capture.json": json.dumps(capture).encode(), "image.bin": bytes(32 * 96),
                    "cloud.bin": struct.pack("<fff", -.18, -.12, 1.)}
        for name, payload in payloads.items():
            (archive / name).write_bytes(payload)
        hashes = {name: hashlib.sha256(payload).hexdigest() for name, payload in payloads.items()}
        (archive / "manifest.json").write_text(json.dumps(hashes), encoding="utf-8")
        profile = archive / "intrinsics.json"
        profile.write_text(json.dumps({"source_ref": "synthetic test", "image_processing": "factory_rectified",
                                       "frame": frame["frame"], "image_wh": [32, 32],
                                       "intrinsics": [[32, 0, 16], [0, 32, 16], [0, 0, 1]]}), encoding="utf-8")
        command = [sys.executable, str(ROOT / "tools/sample_t1_target.py"), str(archive), "--intrinsics",
                   str(profile), "--rotation", "180", "--pixel", "21", "19", "--output"]
        output = self.folder / "target_sampled"
        process = subprocess.run([*command, str(output)], capture_output=True, text=True, timeout=30)
        self.assertEqual(process.returncode, 0, process.stdout + process.stderr)
        result = json.loads((output / "result.json").read_bytes())
        self.assertEqual(result["native_pixel_xy"], [10, 12])
        np.testing.assert_allclose(result["optical_xyz_m"], [-.18, -.12, 1.])
        self.assertFalse(result["calibration_accepted"])
        (archive / "cloud.bin").write_bytes(bytes(12))
        rejected = self.folder / "target_rejected"
        process = subprocess.run([*command, str(rejected)], capture_output=True, text=True, timeout=30)
        self.assertEqual(process.returncode, 1, process.stdout + process.stderr)
        result = json.loads((rejected / "result.json").read_bytes())
        self.assertIn("archive hash mismatch", result["error"])
        self.assertNotIn("optical_xyz_m", result)


if __name__ == "__main__":
    unittest.main()
