"""Automatic prompts for the current handoff frame."""

from dataclasses import dataclass

import numpy as np

BAG_QUERY = "bag."
HANDLE_QUERY = "shopping bag handle. bag strap."
CROPPED_HANDLE_QUERY = "bag handle. bag strap."
FOREARM_QUERY = "robot forearm. robot arm."
HAND_QUERY = "hand."
HANDOFF_QUERIES = (BAG_QUERY, HANDLE_QUERY, CROPPED_HANDLE_QUERY, FOREARM_QUERY, HAND_QUERY)


@dataclass(frozen=True)
class Detection:
    box: tuple[float, float, float, float]
    score: float
    phrase: str

    @property
    def width(self):
        return self.box[2] - self.box[0]

    @property
    def height(self):
        return self.box[3] - self.box[1]

    @property
    def area(self):
        return self.width * self.height

    def prompt(self, object_id, index):
        return {"id": object_id, "frame": index, "box": [round(v, 1) for v in self.box],
                "detector_score": round(self.score, 4), "detector_phrase": self.phrase}


def point_distance(box, points):
    left, top, right, bottom = box
    clipped = np.clip(points, [left, top], [right, bottom])
    return float(np.linalg.norm(clipped - points, axis=1).min())


def handle_of(bag, handle, support_box=None):
    x1, y1, x2, y2 = bag.box
    hx1, hy1, hx2, hy2 = handle.box
    center_x = (hx1 + hx2) / 2
    # The handle has to lead into the upper part of this particular bag.
    return (any(token in handle.phrase.split() for token in ("handle", "strap"))
            and y1 - .43 * bag.height <= hy1 <= y1 + .3 * bag.height
            and x1 - .18 * bag.width <= center_x <= x2 + .18 * bag.width
            and .015 <= handle.area / bag.area <= .65 and hy2 < y2 - .05 * bag.height
            and (support_box is None or box_distance(support_box, handle.box) <= .1 * handle.height))


def upper_bag_region(bag, width, height):
    x1, y1, x2, _ = bag.box
    return (max(0, round(x1 - .5 * bag.width)), max(0, round(y1 - .55 * bag.height)),
            min(width, round(x2 + .5 * bag.width)), min(height, round(y1 + .47 * bag.height)))


def box_distance(first, second):
    a, b, c, d = first
    x, y, z, w = second
    return float(np.hypot(max(a - z, x - c, 0), max(b - w, y - d, 0)))


def find_bag_pair(detector, frame, hands, *, support_box=None):
    height, width = frame.shape[:2]
    bags = [b for b in detector(frame, BAG_QUERY, .24) if b.width >= .025 * width
            and b.height >= .045 * height and b.area <= .36 * width * height and b.height >= .5 * b.width]
    if not bags:
        return None
    handles = detector(frame, HANDLE_QUERY, .25)
    if hands and support_box is None:
        fingertips = np.vstack([np.asarray(hand)[[4, 8, 12, 16, 20]] for hand in hands])
        pairs = [(bag.score + handle.score - gap / width, bag, handle)
                 for bag in bags if bag.score >= .32 and point_distance(bag.box, fingertips) <= .03 * width
                 for handle in handles if handle_of(bag, handle)
                 if (gap := point_distance(handle.box, fingertips)) <= .025 * width]
        if pairs:
            _, bag, handle = max(pairs, key=lambda pair: pair[0])
            return bag, handle

    # A distant or partly occluded grip may be too small for a whole-frame hand landmark.
    for bag in sorted(bags, key=lambda d: -d.score)[:3]:
        window = upper_bag_region(bag, width, height)
        supported = [d for d in handles if handle_of(bag, d, support_box)]
        if not supported:
            cropped = detector(frame, CROPPED_HANDLE_QUERY, .26, region=window)
            supported = [d for d in cropped if handle_of(bag, d, support_box)]
        if supported:
            if support_box is not None:
                return bag, max(supported, key=lambda d: d.score)
            grip_boxes = detector(frame, HAND_QUERY, .45, region=window)
            for handle in sorted(supported, key=lambda d: -d.score):
                if any(box_distance(handle.box, grip.box) <= .1 * handle.height for grip in grip_boxes):
                    return bag, handle
    return None


def find_forearm(detector, frame):
    height, width = frame.shape[:2]
    candidates = detector(frame, FOREARM_QUERY, .25)
    return max((d for d in candidates if in_receiving_view(d.box, width, height)),
               key=lambda d: d.score, default=None)


def in_receiving_view(box, width, height):
    left, top, right, bottom = box
    return (top > .55 * height and bottom > .96 * height and
            .14 * height <= bottom - top <= .44 * height and right - left <= .43 * width)


def find_helper(detector, frame, forearm_box):
    height, width = frame.shape[:2]
    candidates = detector(frame, HAND_QUERY, .42, region=(0, round(.79 * height), width, height))
    for d in sorted(candidates, key=lambda item: -item.score):
        x1, y1, x2, y2 = d.box
        ax1, _, ax2, _ = forearm_box
        if y2 > .983 * height and y1 > .85 * height and x1 < ax2 and x2 > ax1 - .05 * width:
            return d
    return None
