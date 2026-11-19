"""Read and archive factory maps independently of teaching tasks."""

import hashlib
import io
import json
import re
from uuid import uuid4

from PIL import Image


MAP_ID = re.compile(r"[A-Za-z0-9_-]{1,80}")


def map_archive_path(root, map_id, revision):
    if not isinstance(map_id, str) or not MAP_ID.fullmatch(map_id):
        raise ValueError("原厂地图 ID 无效")
    if not isinstance(revision, str) or not re.fullmatch(r"[a-f0-9]{64}", revision):
        raise ValueError("地图备份版本校验值无效")
    return root / map_id / revision


def archive_map(root, metadata, png):
    info = metadata["map_info"]
    with Image.open(io.BytesIO(png)) as image:
        if image.format != "PNG" or image.size != (info["width"], info["height"]):
            raise ValueError("原厂地图 PNG 与地图尺寸不一致")
        image.verify()
    checksum = hashlib.sha256(png).hexdigest()
    if metadata.get("png_sha256", checksum) != checksum:
        raise ValueError("原厂地图 PNG 校验失败")
    metadata = {**metadata, "png_sha256": checksum}
    encoded = json.dumps(metadata, ensure_ascii=False, sort_keys=True, indent=2).encode("utf-8")
    revision = hashlib.sha256(encoded).hexdigest()
    directory = map_archive_path(root, metadata["map_id"], revision)
    directory.mkdir(parents=True, exist_ok=True)
    for name, body in (("factory-map.png", png), ("metadata.json", encoded)):
        target = directory / name
        if target.is_file() and target.read_bytes() == body:
            continue
        temporary = directory / f".{name}.{uuid4().hex}.tmp"
        try:
            temporary.write_bytes(body)
            temporary.replace(target)
        finally:
            temporary.unlink(missing_ok=True)
    return {"map_id": metadata["map_id"], "map_name": metadata["map_name"], "revision": revision}


def backup_current_map(root):
    import rclpy
    from aimdk_msgs.srv import GetCurrentMap, GetMapData
    from rosidl_runtime_py.convert import message_to_ordereddict

    rclpy.init()
    node = rclpy.create_node("lumina_factory_map_backup", enable_rosout=False, start_parameter_services=False)

    def read(kind, request):
        client = node.create_client(kind, "/aimdk_5Fmsgs/srv/" + kind.__name__)
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError(f"原厂地图查询服务未就绪：{kind.__name__}")
        request.header.header.stamp = node.get_clock().now().to_msg()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=8)
        response = future.result() if future.done() else None
        if response is None:
            raise RuntimeError(f"原厂地图查询未返回：{kind.__name__}")
        if response.header.header.code != 0 or response.header.status.value not in (0, 1):
            raise RuntimeError(f"原厂地图查询失败：{response.header.message}")
        return response

    try:
        current = read(GetCurrentMap, GetCurrentMap.Request())
        request = GetMapData.Request()
        request.map_id = current.map_id
        response = read(GetMapData, request)
        meta = response.map_meta_info
        if meta.map_id != current.map_id:
            raise ValueError("原厂返回的地图 ID 与当前地图不一致")
        metadata = {"map_id": meta.map_id, "map_name": meta.map_name, "create_utc_time": meta.create_utc_time,
                    "map_info": message_to_ordereddict(response.map_info)}
        return archive_map(root, metadata, bytes(response.png_data))
    finally:
        node.destroy_node()
        rclpy.shutdown()
