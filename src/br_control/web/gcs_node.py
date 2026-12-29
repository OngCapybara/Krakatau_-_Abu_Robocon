#!/usr/bin/env python3
import json
import math
import os
import struct
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import Pose2D, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Empty

RANGE_SENSORS = [
    "front_l", "front_r",
    "back_l", "back_r",
    "left_f", "left_b",
    "right_f", "right_b",
    "corner_fl", "corner_fr",
    "corner_bl", "corner_br",
]

WEB_DIR = os.path.dirname(os.path.abspath(__file__))
MISSIONS_FILE = os.path.join(WEB_DIR, "missions.json")
SENSOR_CFG_FILE = os.path.join(WEB_DIR, "sensor_config.json")


def load_missions():
    if os.path.exists(MISSIONS_FILE):
        with open(MISSIONS_FILE, "r") as f:
            return json.load(f)
    return {
        "Default": [
            {"name": "Geser kanan", "type": "DRIVE", "x": 0.0, "y": -1.0, "yaw_deg": 0.0, "cmd": ""},
            {"name": "Maju ke tangga", "type": "DRIVE", "x": 1.0, "y": -1.0, "yaw_deg": 0.0, "cmd": ""},
            {"name": "Hadap tangga", "type": "DRIVE", "x": 1.0, "y": -1.0, "yaw_deg": -90.0, "cmd": ""},
        ]
    }


def save_missions(data):
    with open(MISSIONS_FILE, "w") as f:
        json.dump(data, f, indent=2)


def load_sensor_cfg():
    if os.path.exists(SENSOR_CFG_FILE):
        with open(SENSOR_CFG_FILE, "r") as f:
            return json.load(f)
    return {name: 0.25 for name in RANGE_SENSORS}


def save_sensor_cfg(data):
    with open(SENSOR_CFG_FILE, "w") as f:
        json.dump(data, f, indent=2)


class BRGcsNode(Node):
    def __init__(self):
        super().__init__("br_gcs_node")
        self.lock = threading.Lock()
        self.state = {
            "odom": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0},
            "compass_deg": 0.0,
            "ranges": {name: None for name in RANGE_SENSORS},
            "scan": [],
            "mission_status": "IDLE",
            "step_idx": 0,
            "step_total": 0,
        }
        self.mission_queue = []
        self.running_mission = False
        self.estop_active = False

        # Publishers
        self.drive_pub = self.create_publisher(Pose2D, "/br/drive/cmd_pose", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/br/cmd_vel", 10)
        self.stairs_pub = self.create_publisher(String, "/br/stairs/cmd", 10)
        self.gripper_pub = self.create_publisher(String, "/br/gripper/cmd", 10)

        # Service client untuk /reset_world
        self.reset_cli = self.create_client(Empty, "/reset_world")

        # Timer spam cmd_vel=0 saat E-STOP aktif
        self.estop_timer = self.create_timer(0.05, self._estop_tick)

        # Subscribers
        self.create_subscription(Odometry, "/br/odom", self.odom_cb, 10)
        self.create_subscription(Float64, "/br/compass/relative_heading", self.compass_cb, 10)
        self.create_subscription(LaserScan, "/br/scan", self.scan_cb, qos_profile_sensor_data)

        for name in RANGE_SENSORS:
            self.create_subscription(
                Range,
                f"/br/range/{name}",
                lambda raw_msg, n=name: self.range_raw_cb(n, raw_msg),
                qos_profile_sensor_data,
                raw=True,
            )

        self.create_subscription(Bool, "/br/drive/done", self.done_cb, 10)
        self.create_subscription(Bool, "/br/stairs/done", self.done_cb, 10)
        self.create_subscription(Bool, "/br/gripper/done", self.done_cb, 10)

        self.get_logger().info("BR Web GCS aktif di http://localhost:8080")

    def _estop_tick(self):
        if self.estop_active:
            self.cmd_vel_pub.publish(Twist())

    def odom_cb(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.state["odom"] = {
                "x": round(msg.pose.pose.position.x, 3),
                "y": round(msg.pose.pose.position.y, 3),
                "yaw_deg": round(math.degrees(yaw), 1),
            }

    def compass_cb(self, msg: Float64):
        with self.lock:
            self.state["compass_deg"] = round(msg.data, 1)

    def range_raw_cb(self, name: str, raw_msg: bytes):
        val = None
        try:
            msg = deserialize_message(raw_msg, Range)
            r = float(msg.range)
            val = None if (math.isinf(r) or math.isnan(r) or r > 2.0 or r < 0.0) else round(r, 3)
        except Exception:
            if len(raw_msg) >= 4:
                r = struct.unpack("<f", raw_msg[-4:])[0]
                val = None if (math.isinf(r) or math.isnan(r) or r > 2.0 or r < 0.0) else round(r, 3)
        with self.lock:
            self.state["ranges"][name] = val

    def scan_cb(self, msg: LaserScan):
        pts = []
        step = max(1, len(msg.ranges) // 120)
        for i in range(0, len(msg.ranges), step):
            r = msg.ranges[i]
            if math.isfinite(r) and msg.range_min < r < msg.range_max:
                ang = msg.angle_min + i * msg.angle_increment
                pts.append([round(r * math.cos(ang), 2), round(r * math.sin(ang), 2)])
        with self.lock:
            self.state["scan"] = pts

    def done_cb(self, msg: Bool):
        if not msg.data:
            return
        with self.lock:
            if not self.running_mission or self.estop_active:
                return
            self.state["step_idx"] += 1
            if self.state["step_idx"] >= len(self.mission_queue):
                self.running_mission = False
                self.state["mission_status"] = "DONE"
                return
            next_step = self.mission_queue[self.state["step_idx"]]
        self._dispatch_step(next_step)

    def _dispatch_step(self, step: dict):
        t = step.get("type", "DRIVE")
        with self.lock:
            self.state["mission_status"] = f"RUNNING: {step.get('name', t)}"
        if t == "DRIVE":
            msg = Pose2D()
            msg.x = float(step.get("x", 0.0))
            msg.y = float(step.get("y", 0.0))
            msg.theta = math.radians(float(step.get("yaw_deg", 0.0)))
            self.drive_pub.publish(msg)
        elif t == "STAIRS":
            msg = String()
            msg.data = str(step.get("cmd", "climb"))
            self.stairs_pub.publish(msg)
        elif t == "GRIPPER":
            msg = String()
            msg.data = str(step.get("cmd", "open"))
            self.gripper_pub.publish(msg)

    def start_mission(self, steps: list):
        if not steps:
            return
        with self.lock:
            self.estop_active = False
            self.mission_queue = steps
            self.running_mission = True
            self.state["step_idx"] = 0
            self.state["step_total"] = len(steps)
        self._dispatch_step(steps[0])

    def estop(self):
        with self.lock:
            self.running_mission = False
            self.estop_active = True
            self.state["mission_status"] = "E-STOP (LOCKED)"
            ox = self.state["odom"]["x"]
            oy = self.state["odom"]["y"]
            oyaw = self.state["odom"]["yaw_deg"]
        hold = Pose2D()
        hold.x = float(ox)
        hold.y = float(oy)
        hold.theta = math.radians(float(oyaw))
        self.drive_pub.publish(hold)
        self.cmd_vel_pub.publish(Twist())

    def release_estop(self):
        with self.lock:
            self.estop_active = False
            self.state["mission_status"] = "IDLE"

    def reset_world(self):
        if self.reset_cli.wait_for_service(timeout_sec=1.0):
            self.reset_cli.call_async(Empty.Request())
            with self.lock:
                self.running_mission = False
                self.estop_active = False
                self.state["mission_status"] = "WORLD RESET"
            return True
        return False

    def get_state(self):
        with self.lock:
            return dict(self.state)


def make_handler(node: BRGcsNode):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def _send_json(self, data, code=200):
            body = json.dumps(data).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/api/state":
                self._send_json(node.get_state())
                return
            if self.path == "/api/missions":
                self._send_json(load_missions())
                return
            if self.path == "/api/sensor_config":
                self._send_json(load_sensor_cfg())
                return
            html_path = os.path.join(WEB_DIR, "index.html")
            if os.path.exists(html_path):
                with open(html_path, "rb") as f:
                    body = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self._send_json({"error": "index.html not found"}, 404)

        def do_POST(self):
            length = int(self.headers.get("Content-Length", 0))
            raw = self.rfile.read(length).decode("utf-8") if length > 0 else "{}"
            payload = json.loads(raw) if raw else {}

            if self.path == "/api/missions/save":
                name = payload.get("name", "").strip()
                if not name:
                    self._send_json({"ok": False, "error": "Nama misi kosong"}, 400)
                    return
                missions = load_missions()
                missions[name] = payload.get("steps", [])
                save_missions(missions)
                self._send_json({"ok": True, "missions": missions})
            elif self.path == "/api/missions/delete":
                name = payload.get("name", "").strip()
                missions = load_missions()
                if name in missions:
                    del missions[name]
                    save_missions(missions)
                self._send_json({"ok": True, "missions": missions})
            elif self.path == "/api/sensor_config/save":
                cfg = {k: float(v) for k, v in payload.items() if k in RANGE_SENSORS}
                save_sensor_cfg(cfg)
                self._send_json({"ok": True, "config": cfg})
            elif self.path == "/api/mission/run":
                node.start_mission(payload.get("steps", []))
                self._send_json({"ok": True})
            elif self.path == "/api/estop/release":
                node.release_estop()
                self._send_json({"ok": True})
            elif self.path == "/api/estop":
                node.estop()
                self._send_json({"ok": True})
            elif self.path == "/api/reset_world":
                ok = node.reset_world()
                self._send_json({"ok": ok})
            elif self.path == "/api/action":
                t = payload.get("type")
                cmd = payload.get("cmd", "")
                node._dispatch_step({"type": t, "cmd": cmd, "name": f"{t}:{cmd}"})
                self._send_json({"ok": True})
            else:
                self._send_json({"error": "unknown endpoint"}, 404)

    return Handler


def main():
    rclpy.init()
    node = BRGcsNode()
    server = ThreadingHTTPServer(("0.0.0.0", 8080), make_handler(node))
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
