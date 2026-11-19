"""Read the factory perception grid using its own ROS interface package."""

import base64
import json
import time

import numpy as np

TOPIC = "/percep/local_costmap"
UNKNOWN, FREE, OCCUPIED, MASKED, MOVABLE, STRUCTURE = range(6)


def semantic_cells(grid):
    size = grid.width * grid.height
    occupancy = np.asarray(grid.occupancy)
    labels = np.asarray(grid.semantic_class)
    sources = np.asarray(grid.semantic_source)
    if not 0 < size <= 65_536 or any(values.size != size for values in (occupancy, labels, sources)):
        return None
    # ClassRemapT1.json and traversability_policy_v2.yaml.
    people = np.isin(labels, (11, 12))
    # PercepCostmap reports free occupancy independently of semantic labels.
    # A cell can be cleared by geometry while it still carries a furniture label.
    free = (occupancy >= 0) & (occupancy < 60)
    occupied = (occupancy >= 60) & (occupancy <= 100) & (labels != 255) & (sources != 0)
    image_semantics = np.isin(sources, (1, 3))
    movable = occupied & image_semantics & np.isin(labels, (27, 28, 29, 30))
    structure = occupied & image_semantics & np.isin(labels, (2, 16, 17, 18, 19))
    return np.select([people, free, movable, structure, occupied],
                     [MASKED, FREE, MOVABLE, STRUCTURE, OCCUPIED], default=UNKNOWN).astype(np.uint8)


def main():
    from aimdk_msgs.msg import PercepCostmap
    import rclpy
    from rclpy.qos import qos_profile_sensor_data

    rclpy.init()
    node = rclpy.create_node("lumina_semantic_costmap", enable_rosout=False, start_parameter_services=False)
    next_sample = 0.

    def receive(message):
        nonlocal next_sample
        if message.header.frame_id != "odom" or time.monotonic() < next_sample:
            return
        sources = node.get_publishers_info_by_topic(TOPIC)
        if not sources or any(source.node_name != "perception" for source in sources):
            return
        cells = semantic_cells(message)
        if cells is None:
            return
        origin = message.origin
        q = origin.orientation
        stamp = message.header.stamp
        print(json.dumps({"stamp_ns": stamp.sec * 10**9 + stamp.nanosec,
                          "width": message.width, "height": message.height, "resolution": message.resolution,
                          "position": [origin.position.x, origin.position.y],
                          "orientation": [q.x, q.y, q.z, q.w],
                          "cells": base64.b64encode(cells.tobytes()).decode("ascii")},
                         separators=(",", ":")), flush=True)
        next_sample = time.monotonic() + .5

    node.create_subscription(PercepCostmap, TOPIC, receive, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
