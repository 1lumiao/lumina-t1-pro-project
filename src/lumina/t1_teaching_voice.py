"""A bounded factory ASR gate for recalling one explicitly armed task."""

import time
import unicodedata

from .t1_teaching_capture import ASR


def normalize(text):
    return unicodedata.normalize("NFKC", text).strip().strip("。！!？?").strip().casefold()


def wait_for_cue(cue, cancelled, seconds=90):
    import rclpy
    from aimdk_msgs.msg import AsrResult
    from rclpy.qos import qos_profile_sensor_data

    expected = normalize(cue)
    if not expected:
        raise ValueError("请输入完整的语音召回词")
    rclpy.init()
    node = None
    heard = None
    try:
        node = rclpy.create_node("lumina_teaching_voice", enable_rosout=False, start_parameter_services=False)
        armed = time.time_ns()

        def receive(message):
            nonlocal heard
            if not message.is_final or not 0.6 <= message.confidence <= 1 or normalize(message.text) != expected:
                return
            stamp = message.header.stamp
            source = stamp.sec * 10**9 + stamp.nanosec
            if armed <= source <= time.time_ns() + 1_000_000_000:
                heard = {"text": message.text, "event_id": message.event_id, "source_ns": source,
                         "confidence": message.confidence}

        node.create_subscription(AsrResult, ASR, receive, qos_profile_sensor_data)
        until = time.monotonic() + seconds
        while time.monotonic() < until and not cancelled():
            rclpy.spin_once(node, timeout_sec=.1)
            if heard:
                return heard
        if cancelled():
            raise InterruptedError("语音等待已取消")
        raise RuntimeError("未收到匹配的原厂最终语音识别结果")
    finally:
        if node:
            node.destroy_node()
        rclpy.shutdown()
