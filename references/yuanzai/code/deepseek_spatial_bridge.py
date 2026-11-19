"""Read-only spatial observations from the brain board's local ROS graph."""

import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from deepseek_depth import DepthObservations


def main():
    import rclpy
    rclpy.init()
    node = rclpy.create_node("deeptouch_spatial_bridge")
    observations = DepthObservations(node)
    cache = {"body": b'{"bridge_ready":false}'}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path != "/spatial":
                self.send_error(404)
                return
            body = cache["body"]
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format, *args):
            pass

    server = ThreadingHTTPServer((os.environ.get("T1_SPATIAL_BIND", "127.0.0.1"),
                                 int(os.environ.get("T1_SPATIAL_PORT", "18768"))), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    previous = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() - previous >= 0.5:
                snapshot = observations.snapshot()
                snapshot.update(bridge_ready=True, bridge_generated_at=time.time(),
                                transport="brain_board_readonly_bridge")
                cache["body"] = json.dumps(snapshot, allow_nan=False).encode()
                previous = time.monotonic()
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
