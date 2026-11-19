"""Use factory-rectified RGB images with their matching point-cloud calibration."""

import json
import math
import os
import re

from deepseek_rgbd import make_pair


def extract_rectified_intrinsics(log):
    pattern = r"Stereo calibration rectified: output=(\d+)x(\d+) baseline_m=([\d.eE+-]+) K_left=\[([^\]]+)\] K_right=\[([^\]]+)\]"
    matches = list(re.finditer(pattern, log))
    if not matches:
        raise ValueError("厂家日志未包含完整的校正后内参")
    match = matches[-1]
    matrices = {}
    for side, group in (("left", 4), ("right", 5)):
        values = [float(value) for value in re.split(r"[,;\s]+", match.group(group).strip())]
        if len(values) != 9 or not all(math.isfinite(value) for value in values) or values[0] <= 0 or values[4] <= 0 or values[6:] != [0, 0, 1]:
            raise ValueError("厂家日志中的相机矩阵无效")
        matrices[side] = {"fx": values[0], "fy": values[4], "cx": values[2], "cy": values[5],
                          "matrix": values}
    return {"image_width": int(match.group(1)), "image_height": int(match.group(2)),
            "baseline_m": float(match.group(3)), "intrinsics": matrices,
            "source_line": match.group(0), "applies_to": "factory_rectified_images_only",
            "raw_jpeg_compatible": False}


class FactoryCamera:
    def __init__(self, node, observations):
        self.node, self.observations = node, observations
        self.config = None
        self.images = []
        self.clouds = []
        self.subscriptions = []
        path = os.environ.get("T1_FACTORY_CAMERA_CONFIG")
        if not path:
            return
        with open(path) as stream:
            config = json.load(stream)
        for field in ("image_topic", "cloud_topic", "image_frame", "camera_id"):
            if not isinstance(config.get(field), str) or not config[field]:
                raise ValueError("厂家图像配置缺少字段：" + field)
        calibration = config["calibration"]
        if calibration["camera_id"] != config["camera_id"] or calibration["cloud_topic"] != config["cloud_topic"]:
            raise ValueError("厂家图像与点云标定来源不一致")
        if config.get("image_processing") != "factory_rectified":
            raise ValueError("该入口只接受厂家实际校正后的RGB图像")
        from sensor_msgs.msg import Image, PointCloud2
        from rclpy.qos import qos_profile_sensor_data
        self.config = config
        self.subscriptions = [
            node.create_subscription(Image, config["image_topic"], lambda message: self.receive(self.images, message), qos_profile_sensor_data),
            node.create_subscription(PointCloud2, config["cloud_topic"], lambda message: self.receive(self.clouds, message), qos_profile_sensor_data)]

    def receive(self, records, message):
        import time
        records.append((message, time.monotonic()))
        del records[:-12]

    def matching_pair(self):
        if not self.images or not self.clouds:
            return None
        calibration = self.config['calibration']
        for image, received in reversed(self.images):
            stamp = image.header.stamp.sec + image.header.stamp.nanosec * 1e-9
            if stamp <= max(getattr(self, 'last_capture_stamp', 0), getattr(self, 'minimum_capture_stamp', 0)):
                continue
            cloud, cloud_received = min(self.clouds, key=lambda entry: abs(
                entry[0].header.stamp.sec + entry[0].header.stamp.nanosec * 1e-9 - stamp))
            skew = abs(cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9 - stamp)
            if skew <= calibration.get('max_time_skew_sec', .2):
                return image, received, cloud, cloud_received, stamp, skew
        return None

    def capture(self):
        import time
        pair = self.matching_pair()
        if pair is None:
            raise ValueError('厂家RGB与点云缓存中没有新的时间匹配数据对')
        image, received, cloud, cloud_received, stamp, skew = pair
        calibration = self.config['calibration']
        if time.monotonic() - received > 3:
            raise ValueError("厂家校正图像未更新")
        if stamp <= 0:
            raise ValueError("厂家校正图像没有有效采集时间戳")
        geometry = {"camera_id": self.config["camera_id"], "width": image.width,
                    "height": image.height, "stamp_sec": stamp}
        if image.header.frame_id != self.config["image_frame"] or cloud.header.frame_id != calibration["cloud_frame"]:
            raise ValueError("厂家图像/点云frame与配置不一致")
        if (image.width, image.height) != (calibration["image_width"], calibration["image_height"]):
            raise ValueError("厂家图像尺寸与配置不一致")
        if skew > calibration.get("max_time_skew_sec", .2):
            raise ValueError("厂家图像/点云未匹配到相近时刻")
        encoded = encode_rgb(image, self.config.get("channel_order"))
        self.observations.rgb_cloud_sample = (cloud, cloud_received)
        self.observations.projection_calibration = calibration
        self.observations.virtual_reference = None
        self.observations.rgb_display_rotation = self.config.get('display_rotation_degrees', 0)
        pair = make_pair(encoded, cloud, calibration, self.observations.rgb_display_rotation,
                         self.config.get('depth_max_m', 5.0))
        observation = self.observations.snapshot()
        # This exact image/cloud pair is distinct from the generic live-topic
        # snapshot, whose older samples may age while rendering the overlay.
        observation['rgb_depth_pair'] = {
            'available': True, 'stamp_sec': stamp, 'time_skew_sec': skew,
            'image_frame': image.header.frame_id, 'cloud_frame': cloud.header.frame_id,
            'projected_point_count': pair.get('projected_point_count'),
            'registration_source': 'configured_factory_rectified_intrinsics',
            'scope': 'captured_same_frame_pair; not current obstacle clearance'}
        observation['camera_registration_verified'] = True
        observation['navigation_readiness'] = {
            'scope': 'this_camera_observation_only',
            'rgb_depth_registration_available': True,
            'target_map_position_checked': False,
            'navigation_execution_checked': False,
            'note': '用locate_target的实际TF回执确认地图位置；用原厂导航回执确认执行。相机观察未检查不表示接口不可用。'}
        self.last_capture_stamp = stamp
        return {"camera_id": geometry["camera_id"], "captured_at": stamp, "image_geometry": geometry,
                "view_type": "factory_rectified_rgb", "time_skew_sec": skew,
                "image_topic": self.config["image_topic"], "cloud_topic": self.config["cloud_topic"],
                **pair,
                "depth_observation": observation}


def encode_rgb(message, channel_order=None):
    import cv2
    import numpy as np
    encoding = message.encoding
    if encoding == "8UC3" and channel_order in ("bgr", "rgb"):
        encoding = channel_order + "8"
    if encoding not in ("bgr8", "rgb8"):
        raise ValueError("厂家RGB入口目前支持bgr8/rgb8，不将语义掩码当RGB")
    if message.step < message.width * 3 or len(message.data) < message.height * message.step:
        raise ValueError("厂家图像行跨度与数据长度不一致")
    image = np.frombuffer(message.data, dtype=np.uint8, count=message.height * message.step).reshape(message.height, message.step)
    image = image[:, :message.width * 3].reshape(message.height, message.width, 3)
    if encoding == "rgb8":
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    success, encoded = cv2.imencode('.jpg', image)
    if not success:
        raise ValueError("厂家RGB编码失败")
    return bytes(encoded)


def main():
    import argparse
    from pathlib import Path
    parser = argparse.ArgumentParser(description="提取厂家日志中校正后的相机矩阵，不生成未知的frame变换")
    parser.add_argument("log", type=Path)
    parser.add_argument("output", type=Path)
    arguments = parser.parse_args()
    result = extract_rectified_intrinsics(arguments.log.read_text(errors="replace"))
    result["log_file"] = str(arguments.log)
    arguments.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps({"image_width": result["image_width"], "image_height": result["image_height"],
                      "raw_jpeg_compatible": False}))


if __name__ == "__main__":
    main()
