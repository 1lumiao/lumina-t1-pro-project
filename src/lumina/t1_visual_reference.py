"""Compare a current view with labelled examples saved by the teaching program."""
import math

import numpy as np
from PIL import Image


def reference_frames(spec):
    required = {'region', 'positive', 'negative'}
    if (not isinstance(spec, dict) or not required <= spec.keys() <= required | {'color'}
            or ('color' in spec and type(spec['color']) is not bool)):
        raise ValueError('视觉参考需要验收区域及事实成立与不成立的示教画面')
    region = spec['region']
    if (not isinstance(region, list) or len(region) != 4
            or any(type(value) not in (int, float) or not 0 <= value <= 1 for value in region)
            or not (region[0] < region[2] and region[1] < region[3])):
        raise ValueError('region 应为归一化的左、上、右、下坐标')
    for state in ('positive', 'negative'):
        refs = spec[state]
        if (not isinstance(refs, list) or not refs
                or any(not isinstance(ref, str) or not ref.startswith('F')
                       or not ref[1:].isascii() or not ref[1:].isdigit() for ref in refs)):
            raise ValueError('视觉参考必须使用示教帧编号')
    frames = {*spec['positive'], *spec['negative']}
    if len(frames) != len(spec['positive']) + len(spec['negative']):
        raise ValueError('两类参考画面不得重复')
    return frames


class VisualReference:
    def __init__(self, spec, read_frame):
        reference_frames(spec)
        self.region = spec['region']
        self.color = spec.get('color', False)
        self.positive = [self.patch(read_frame(name)) for name in spec['positive']]
        self.negative = [self.patch(read_frame(name)) for name in spec['negative']]
        self.separation = min(self.distance(a, b) for a in self.positive for b in self.negative)

    def patch(self, image):
        left, top, right, bottom = self.region
        width, height = image.size
        bounds = (math.floor(left * width), math.floor(top * height),
                  math.ceil(right * width), math.ceil(bottom * height))
        patch = image.crop(bounds).convert('RGB' if self.color else 'L').resize(
            (48, 48), Image.Resampling.BILINEAR)
        values = np.asarray(patch, dtype=np.float32) / 255.
        return (values - values.mean()) / max(float(values.std()), .08)

    @staticmethod
    def distance(a, b):
        return float(np.mean(np.abs(a - b)))

    def classify(self, image):
        current = self.patch(image)
        positive = min(self.distance(current, reference) for reference in self.positive)
        negative = min(self.distance(current, reference) for reference in self.negative)
        # Use the separation measured on the taught viewpoints. Reject frames
        # outside either class neighbourhood or too close to the boundary.
        matched = (self.separation > 0 and min(positive, negative) < self.separation / 2
                   and abs(positive - negative) >= self.separation / 4)
        return positive < negative if matched else None, {
            'region': self.region, 'positive_distance': positive, 'negative_distance': negative,
            'reference_separation': self.separation, 'matched_view': matched}
