import base64
import json
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
from http.server import HTTPServer

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid


HTML_PAGE = """<!doctype html>
<html lang="en">
  <head>
    <meta charset="utf-8" />
    <meta name="viewport" content="width=device-width, initial-scale=1" />
    <title>SLAM Map Viewer</title>
    <style>
      :root { color-scheme: light; }
      body {
        margin: 0;
        font-family: "IBM Plex Mono", "Fira Mono", "JetBrains Mono", monospace;
        background: radial-gradient(circle at 20% 20%, #f7f7f2, #eae7dd 60%, #dcd6c7 100%);
        color: #1c1c1c;
      }
      header {
        display: flex;
        align-items: baseline;
        justify-content: space-between;
        padding: 16px 20px;
        border-bottom: 1px solid #c4b9a6;
        background: rgba(255, 255, 255, 0.7);
        backdrop-filter: blur(6px);
      }
      h1 {
        font-size: 18px;
        margin: 0;
        letter-spacing: 0.02em;
      }
      .status {
        font-size: 12px;
        color: #4f4b40;
      }
      main {
        padding: 16px 20px 24px;
      }
      #mapCanvas {
        width: 100%;
        max-width: 980px;
        border: 2px solid #3f3a2f;
        background: #fffdf7;
        box-shadow: 0 10px 30px rgba(33, 29, 20, 0.18);
      }
      .meta {
        margin-top: 10px;
        font-size: 12px;
        color: #4f4b40;
      }
    </style>
  </head>
  <body>
    <header>
      <h1>SLAM Map Viewer</h1>
      <div class="status" id="status">Waiting for map...</div>
    </header>
    <main>
      <canvas id="mapCanvas" width="10" height="10"></canvas>
      <div class="meta" id="meta"></div>
    </main>
    <script>
      const statusEl = document.getElementById("status");
      const metaEl = document.getElementById("meta");
      const canvas = document.getElementById("mapCanvas");
      const ctx = canvas.getContext("2d");
      let lastStamp = 0;

      function b64ToBytes(b64) {
        const binary = atob(b64);
        const bytes = new Uint8Array(binary.length);
        for (let i = 0; i < binary.length; i += 1) {
          bytes[i] = binary.charCodeAt(i);
        }
        return bytes;
      }

      async function fetchMap() {
        try {
          const resp = await fetch("/map.json", { cache: "no-store" });
          if (resp.status === 204) {
            statusEl.textContent = "No map yet...";
            return;
          }
          if (!resp.ok) {
            statusEl.textContent = "Map fetch failed";
            return;
          }
          const payload = await resp.json();
          if (payload.stamp <= lastStamp) {
            statusEl.textContent = "Map up to date";
            return;
          }
          lastStamp = payload.stamp;
          const bytes = b64ToBytes(payload.data);
          const width = payload.width;
          const height = payload.height;
          canvas.width = width;
          canvas.height = height;
          const imageData = ctx.createImageData(width, height);
          for (let i = 0, j = 0; i < bytes.length; i += 1, j += 4) {
            const value = bytes[i];
            imageData.data[j] = value;
            imageData.data[j + 1] = value;
            imageData.data[j + 2] = value;
            imageData.data[j + 3] = 255;
          }
          ctx.putImageData(imageData, 0, 0);
          statusEl.textContent = "Updated";
          metaEl.textContent = `Size: ${width}x${height} | Resolution: ${payload.resolution.toFixed(3)} m/px`;
        } catch (err) {
          statusEl.textContent = "Map fetch error";
        }
      }

      setInterval(fetchMap, 500);
      fetchMap();
    </script>
  </body>
</html>
"""


class MapState:
    def __init__(self):
        self.lock = threading.Lock()
        self.width = 0
        self.height = 0
        self.resolution = 0.0
        self.stamp = 0.0
        self.data_b64 = None


class ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True


class MapRequestHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/" or self.path == "/index.html":
            body = HTML_PAGE.encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if self.path == "/map.json":
            state = self.server.map_state
            with state.lock:
                if state.data_b64 is None:
                    self.send_response(HTTPStatus.NO_CONTENT)
                    self.end_headers()
                    return
                payload = {
                    "width": state.width,
                    "height": state.height,
                    "resolution": state.resolution,
                    "stamp": state.stamp,
                    "data": state.data_b64,
                }
            body = json.dumps(payload).encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        self.send_response(HTTPStatus.NOT_FOUND)
        self.end_headers()

    def log_message(self, format, *args):
        return


class MapWebServer(Node):
    def __init__(self):
        super().__init__("map_web_server")
        self.map_topic = self.declare_parameter("map_topic", "/map").value
        self.host = self.declare_parameter("host", "0.0.0.0").value
        self.port = int(self.declare_parameter("port", 8080).value)
        self.state = MapState()
        self.sub = self.create_subscription(
            OccupancyGrid, self.map_topic, self.map_callback, 10
        )
        self.server = ThreadedHTTPServer((self.host, self.port), MapRequestHandler)
        self.server.map_state = self.state
        self.server_thread = threading.Thread(
            target=self.server.serve_forever, daemon=True
        )
        self.server_thread.start()
        self.get_logger().info(
            f"Map web server listening on http://{self.host}:{self.port}"
        )

    def map_callback(self, msg: OccupancyGrid):
        width = int(msg.info.width)
        height = int(msg.info.height)
        if width == 0 or height == 0:
            return
        total = width * height
        if total != len(msg.data):
            self.get_logger().warning("Map size mismatch, skipping update")
            return
        data = bytearray(total)
        for i, value in enumerate(msg.data):
            if value < 0:
                data[i] = 205
            else:
                mapped = 255 - int((value / 100.0) * 255)
                if mapped < 0:
                    mapped = 0
                if mapped > 255:
                    mapped = 255
                data[i] = mapped
        data_b64 = base64.b64encode(data).decode("ascii")
        with self.state.lock:
            self.state.width = width
            self.state.height = height
            self.state.resolution = float(msg.info.resolution)
            self.state.stamp = time.time()
            self.state.data_b64 = data_b64

    def destroy_node(self):
        try:
            self.server.shutdown()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MapWebServer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
