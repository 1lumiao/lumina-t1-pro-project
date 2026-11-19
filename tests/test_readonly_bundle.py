"""Ensure board delivery includes only fixed reader code, never private assets."""
import hashlib
import json
import sys
import unittest
import uuid
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from build_readonly_bundle import FILES, build


class ReadonlyBundleTests(unittest.TestCase):
    def test_bundle_roundtrip_has_only_reviewed_sources(self):
        destination = ROOT / "runs/20261105_p1_readonly_001/tests" / (uuid.uuid4().hex + ".zip")
        metadata = build(destination)
        self.assertEqual(hashlib.sha256(destination.read_bytes()).hexdigest(), metadata["sha256"])
        with zipfile.ZipFile(destination) as archive:
            expected = {"lumina-readonly/" + name for name in FILES} | {"lumina-readonly/bundle-manifest.json"}
            self.assertEqual(set(archive.namelist()), expected)
            for item in metadata["files"]:
                self.assertEqual(hashlib.sha256(archive.read("lumina-readonly/" + item["path"])).hexdigest(), item["sha256"])
            self.assertTrue(all(".private" not in name and "robot-access" not in name for name in archive.namelist()))
        with self.assertRaises(ValueError):
            build(destination)

    def test_source_whitelist_excludes_reference_data_and_credentials(self):
        self.assertTrue(all(name.startswith(("src/", "tools/", "configs/", "docs/")) for name in FILES))
        self.assertEqual(len(FILES), len(set(FILES)))
        self.assertFalse(any(name.startswith(("references/", "runs/", ".private/")) for name in FILES))


if __name__ == "__main__":
    unittest.main()
