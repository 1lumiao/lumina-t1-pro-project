"""Place checks for navigation replay, using only live RGB and taught RGB."""

from io import BytesIO
import json

import cv2
import numpy as np
from PIL import Image


class ReferenceMatcher:
    def __init__(self):
        cv2.setNumThreads(2)
        self.detector = cv2.SIFT_create(nfeatures=600, contrastThreshold=.02)
        self.matcher = cv2.BFMatcher(cv2.NORM_L2)

    def describe(self, rgb):
        grey = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        grey = cv2.resize(grey, (320, 240), interpolation=cv2.INTER_AREA)
        points, descriptors = self.detector.detectAndCompute(grey, None)
        return np.asarray([point.pt for point in points], dtype=np.float32), descriptors

    def compare(self, current, reference, *, median_limit=21., lower_limit=25.):
        current_xy, current_desc = current
        reference_xy, reference_desc = reference
        result = {"matched": False, "inliers": 0}
        if current_desc is None or reference_desc is None or len(reference_desc) < 2:
            return result
        pairs = self.matcher.knnMatch(current_desc, reference_desc, k=2)
        matches = [first for first, second in pairs if first.distance < .72 * second.distance]
        if len(matches) < 18:
            return result
        live = current_xy[[match.queryIdx for match in matches]]
        taught = reference_xy[[match.trainIdx for match in matches]]
        transform, mask = cv2.estimateAffinePartial2D(live, taught, method=cv2.RANSAC, ransacReprojThreshold=3.)
        if transform is None:
            return result
        inliers = mask.ravel().astype(bool)
        live, taught = live[inliers], taught[inliers]
        flow = np.linalg.norm(live - taught, axis=1)
        near = taught[:, 1] >= 120
        scale = float(np.linalg.norm(transform[0, :2]))
        coverage = np.percentile(taught, 90, axis=0) - np.percentile(taught, 10, axis=0)
        median = float(np.median(flow))
        near_median = float(np.median(flow[near])) if near.any() else None
        matched = (len(live) >= 18 and np.count_nonzero(near) >= 5 and coverage[0] >= 60 and coverage[1] >= 38
                   and .78 <= scale <= 1.26 and median <= median_limit and near_median <= lower_limit)
        return {"matched": bool(matched), "inliers": len(live), "lower_inliers": int(near.sum()),
                "median_displacement_px": median, "lower_displacement_px": near_median, "scale": scale,
                "coverage_wh_px": coverage.tolist()}


class TeachingMemory:
    def __init__(self, manifest, *, image_replay):
        document = json.loads(manifest.read_text(encoding="utf-8"))
        if document["version"] != 1:
            raise ValueError("Unsupported teaching memory version")
        self.entries = document["images" if image_replay else "stages"]
        if not self.entries:
            raise ValueError("Teaching memory has no checkpoints")
        self.matcher = ReferenceMatcher()
        self.tolerance = {"median_limit": 14., "lower_limit": 17.} if image_replay else {}
        self.index = 0
        self.references = []
        for entry in self.entries:
            data = (manifest.parent / entry["image"]).read_bytes()
            with Image.open(BytesIO(data)) as ref:
                features = self.matcher.describe(np.asarray(ref.convert("RGB")))
            self.references.append((data, features))

    @property
    def complete(self):
        return self.index == len(self.entries)

    @property
    def current(self):
        return self.entries[self.index]

    @property
    def goal_image(self):
        return self.references[self.index][0]

    def check(self, rgb):
        reference = self.current["image"]
        result = self.matcher.compare(self.matcher.describe(rgb), self.references[self.index][1], **self.tolerance)
        if result["matched"]:
            self.index += 1
        return {"image": reference, **result}
