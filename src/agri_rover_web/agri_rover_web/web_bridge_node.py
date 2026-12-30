import json
import math
import mimetypes
import os
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from agri_rover_interfaces.action import InspectGreenhouse
from agri_rover_interfaces.msg import CropObservationArray, ObstacleArray, RoverTelemetry
from agri_rover_interfaces.srv import ManageObstacle, SetControlMode, TriggerWorldEvent
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class WebBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("web_bridge_node")
        self.declare_parameter("port", 8080)
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("greenhouse.width", 16.0)
        self.declare_parameter("greenhouse.height", 10.8)
        self.declare_parameter("greenhouse.bed_x_min", 2.8)
        self.declare_parameter("greenhouse.bed_x_max", 13.2)
        self.declare_parameter("greenhouse.bed_width", 0.80)
        self.declare_parameter("greenhouse.aisle_width", 2.10)
        self.declare_parameter("greenhouse.num_beds", 3)
        self.declare_parameter("rover.radius", 0.26)

        self._lock = threading.Lock()
        self._world_meta = self._build_world_meta()
        self._last_vel_sample = 0.0
        self._state = {
            "source": "ros2",
            "timestamp": time.time(),
            "world": self._world_meta,
            "rover": {
                "x": 1.35,
                "y": 0.5 * self._world_meta["aisle_width"],
                "yaw": 0.0,
                "linear_vel": 0.0,
                "angular_vel": 0.0,
                "radius": float(self.get_parameter("rover.radius").value),
            },
            "telemetry": {
                "control_mode": "AUTO",
                "strategy": "SMART",
                "mission_state": "IDLE",
                "progress_ratio": 0.0,
                "battery_pct": 100.0,
                "tank_pct": 100.0,
                "greenhouse_health_pct": 94.0,
                "total_plants": 48,
                "scanned_plants": 0,
                "dry_plants": 0,
                "diseased_plants": 0,
                "treated_plants": 0,
                "spread_events": 0,
                "min_obstacle_distance": 6.5,
                "active_aisle": 1,
                "target_plant_id": -1,
                "on_puddle": False,
                "heatwave_active": False,
                "heatwave_remaining_sec": 0.0,
                "challenge_active": False,
                "challenge_finished": False,
                "challenge_remaining_sec": 90.0,
                "challenge_grade": "",
            },
            "scan": {
                "angle_min": -math.pi,
                "angle_increment": 0.0,
                "range_max": 6.5,
                "mount_x_offset": 0.12,
                "ranges": [],
            },
            "plants": [],
            "obstacles": [],
            "planned_path": [],
            "traversed_path": [],
            "velocity_history": [],
        }

        self.create_subscription(Odometry, "/odom", self._on_odom, 20)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(CropObservationArray, "/agri/crop_map", self._on_crop_map, 10)
        self.create_subscription(ObstacleArray, "/agri/obstacles", self._on_obstacles, 10)
        self.create_subscription(RoverTelemetry, "/agri/telemetry", self._on_telemetry, 10)
        self.create_subscription(Path, "/agri/planned_path", self._on_planned_path, 10)
        self.create_subscription(Path, "/agri/traversed_path", self._on_traversed_path, 10)

        self._manual_pub = self.create_publisher(Twist, "/agri/manual_cmd_vel", 20)
        self._mode_client = self.create_client(SetControlMode, "/agri/set_control_mode")
        self._obstacle_client = self.create_client(ManageObstacle, "/agri/manage_obstacle")
        self._world_event_client = self.create_client(TriggerWorldEvent, "/agri/trigger_event")
        self._ctrl_event_client = self.create_client(TriggerWorldEvent, "/agri/controller_event")
        self._inspect_action = ActionClient(self, InspectGreenhouse, "/agri/inspect_greenhouse")

        self._web_dir = self._resolve_web_dir()
        self._port = int(self.get_parameter("port").value)
        self._host = str(self.get_parameter("host").value)
        self._server = self._start_http_server()

        self.get_logger().info(
            f"Web monitor available at http://localhost:{self._port} (static dir: {self._web_dir})"
        )

    def _build_world_meta(self) -> dict:
        width = float(self.get_parameter("greenhouse.width").value)
        height = float(self.get_parameter("greenhouse.height").value)
        bed_x_min = float(self.get_parameter("greenhouse.bed_x_min").value)
        bed_x_max = float(self.get_parameter("greenhouse.bed_x_max").value)
        bed_width = float(self.get_parameter("greenhouse.bed_width").value)
        aisle_width = float(self.get_parameter("greenhouse.aisle_width").value)
        num_beds = int(self.get_parameter("greenhouse.num_beds").value)

        beds = []
        for i in range(num_beds):
            y_min = aisle_width + i * (bed_width + aisle_width)
            beds.append({
                "index": i + 1,
                "x_min": bed_x_min,
                "y_min": round(y_min, 3),
                "x_max": bed_x_max,
                "y_max": round(y_min + bed_width, 3),
            })

        aisles = [
            round(0.5 * aisle_width + i * (aisle_width + bed_width), 3)
            for i in range(num_beds + 1)
        ]
        return {
            "width": width,
            "height": height,
            "aisle_width": aisle_width,
            "bed_width": bed_width,
            "dock": {"x": 0.92, "y": aisles[0] if aisles else 1.05},
            "beds": beds,
            "aisles": aisles,
        }

    def _resolve_web_dir(self) -> str:
        try:
            share_dir = get_package_share_directory("agri_rover_web")
            candidate = os.path.join(share_dir, "web")
            if os.path.isdir(candidate):
                return candidate
        except Exception:
            pass
        return os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "web"))

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        now_t = time.time()
        with self._lock:
            self._state["rover"]["x"] = round(msg.pose.pose.position.x, 4)
            self._state["rover"]["y"] = round(msg.pose.pose.position.y, 4)
            self._state["rover"]["yaw"] = round(yaw, 4)
            self._state["rover"]["linear_vel"] = round(msg.twist.twist.linear.x, 3)
            self._state["rover"]["angular_vel"] = round(msg.twist.twist.angular.z, 3)
            self._state["timestamp"] = now_t
            if now_t - self._last_vel_sample >= 0.10:
                self._last_vel_sample = now_t
                hist = self._state["velocity_history"]
                hist.append([round(msg.twist.twist.linear.x, 3), round(msg.twist.twist.angular.z, 3)])
                if len(hist) > 140:
                    del hist[:-140]

    def _on_scan(self, msg: LaserScan) -> None:
        ranges = [
            round(float(r), 3) if math.isfinite(r) else round(float(msg.range_max), 3)
            for r in msg.ranges
        ]
        with self._lock:
            self._state["scan"] = {
                "angle_min": float(msg.angle_min),
                "angle_increment": float(msg.angle_increment),
                "range_max": float(msg.range_max),
                "mount_x_offset": 0.12,
                "ranges": ranges,
            }

    def _on_crop_map(self, msg: CropObservationArray) -> None:
        plants = [
            {
                "id": int(p.plant_id),
                "row": int(p.row_index),
                "x": round(float(p.x), 3),
                "y": round(float(p.y), 3),
                "status": int(p.status),
                "health": round(float(p.health_score), 3),
                "moisture": round(float(p.moisture_pct), 1),
                "temp": round(float(p.temperature_c), 1),
                "treating": bool(p.being_treated),
            }
            for p in msg.observations
        ]
        with self._lock:
            self._state["plants"] = plants

    def _on_obstacles(self, msg: ObstacleArray) -> None:
        obstacles = [
            {
                "id": int(o.obstacle_id),
                "type": int(o.obstacle_type),
                "x": round(float(o.x), 3),
                "y": round(float(o.y), 3),
                "radius": round(float(o.radius), 3),
                "vx": round(float(o.vx), 3),
                "vy": round(float(o.vy), 3),
            }
            for o in msg.obstacles
        ]
        with self._lock:
            self._state["obstacles"] = obstacles

    def _on_telemetry(self, msg: RoverTelemetry) -> None:
        with self._lock:
            self._state["telemetry"] = {
                "control_mode": msg.control_mode,
                "strategy": msg.strategy,
                "mission_state": msg.mission_state,
                "progress_ratio": round(float(msg.progress_ratio), 4),
                "battery_pct": round(float(msg.battery_pct), 1),
                "tank_pct": round(float(msg.tank_pct), 1),
                "greenhouse_health_pct": round(float(msg.greenhouse_health_pct), 1),
                "total_plants": int(msg.total_plants),
                "scanned_plants": int(msg.scanned_plants),
                "dry_plants": int(msg.dry_plants),
                "diseased_plants": int(msg.diseased_plants),
                "treated_plants": int(msg.treated_plants),
                "spread_events": int(msg.spread_events),
                "min_obstacle_distance": round(float(msg.min_obstacle_distance), 2),
                "active_aisle": int(msg.active_aisle),
                "target_plant_id": int(msg.target_plant_id),
                "on_puddle": bool(msg.on_puddle),
                "heatwave_active": bool(msg.heatwave_active),
                "heatwave_remaining_sec": round(float(msg.heatwave_remaining_sec), 1),
                "challenge_active": bool(msg.challenge_active),
                "challenge_finished": bool(msg.challenge_finished),
                "challenge_remaining_sec": round(float(msg.challenge_remaining_sec), 1),
                "challenge_grade": msg.challenge_grade,
            }

    def _on_planned_path(self, msg: Path) -> None:
        step = max(1, len(msg.poses) // 240)
        pts = [
            [round(p.pose.position.x, 3), round(p.pose.position.y, 3)]
            for p in msg.poses[::step]
        ]
        if msg.poses:
            last = msg.poses[-1].pose.position
            pts.append([round(last.x, 3), round(last.y, 3)])
        with self._lock:
            self._state["planned_path"] = pts

    def _on_traversed_path(self, msg: Path) -> None:
        step = max(1, len(msg.poses) // 450)
        pts = [
            [round(p.pose.position.x, 3), round(p.pose.position.y, 3)]
            for p in msg.poses[::step]
        ]
        if msg.poses:
            last = msg.poses[-1].pose.position
            pts.append([round(last.x, 3), round(last.y, 3)])
        with self._lock:
            self._state["traversed_path"] = pts

    def snapshot_json(self) -> str:
        with self._lock:
            return json.dumps(self._state, separators=(",", ":"))

    def _call_sync(self, client, req, timeout_sec: float = 2.0):
        if not client.wait_for_service(timeout_sec=1.0):
            return None
        future = client.call_async(req)
        deadline = time.monotonic() + timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        return future.result() if future.done() else None

    def set_control_mode(self, mode: str, strategy: str = "") -> dict:
        req = SetControlMode.Request()
        req.mode = mode.upper() if mode else ""
        req.strategy = strategy.upper() if strategy else ""
        res = self._call_sync(self._mode_client, req)
        if res is None:
            return {"ok": False, "message": "Control mode service unavailable."}
        if req.mode == "RESET" and res.success:
            with self._lock:
                self._state["velocity_history"] = []
        return {
            "ok": bool(res.success),
            "mode": res.current_mode,
            "strategy": res.current_strategy,
            "message": res.message,
        }

    def manage_obstacle(
        self, action: str, x: float, y: float, radius: float = 0.0, obs_type: str = "crate"
    ) -> dict:
        req = ManageObstacle.Request()
        action_map = {
            "add": ManageObstacle.Request.ACTION_ADD,
            "remove": ManageObstacle.Request.ACTION_REMOVE_NEAREST,
            "clear": ManageObstacle.Request.ACTION_CLEAR_ALL,
        }
        type_map = {
            "crate": ManageObstacle.Request.TYPE_CRATE,
            "worker": ManageObstacle.Request.TYPE_WORKER,
            "puddle": ManageObstacle.Request.TYPE_PUDDLE,
        }
        if action not in action_map:
            return {"ok": False, "message": f"Unknown obstacle action: {action}"}
        req.action = action_map[action]
        req.obstacle_type = type_map.get(obs_type.lower(), ManageObstacle.Request.TYPE_CRATE)
        req.x = float(x)
        req.y = float(y)
        req.radius = float(radius)

        res = self._call_sync(self._obstacle_client, req)
        if res is None:
            return {"ok": False, "message": "Obstacle service unavailable."}
        return {
            "ok": bool(res.success),
            "obstacle_id": int(res.obstacle_id),
            "active_count": int(res.active_count),
            "message": res.message,
        }

    def trigger_event(self, event_type: str, x: float = 0.0, y: float = 0.0, plant_id: int = 0) -> dict:
        ev = event_type.upper()
        req = TriggerWorldEvent.Request()
        req.event_type = ev
        req.x = float(x)
        req.y = float(y)
        req.plant_id = int(plant_id)

        client = (
            self._ctrl_event_client
            if ev in ("RECALL_DOCK", "MANUAL_TREAT")
            else self._world_event_client
        )
        res = self._call_sync(client, req)
        if res is None:
            return {"ok": False, "message": "Event service unavailable."}
        if ev == "START_CHALLENGE" and res.success:
            with self._lock:
                self._state["velocity_history"] = []
        return {"ok": bool(res.success), "message": res.message}

    def dispatch_inspection(self, target_aisle: int, reset_observations: bool) -> dict:
        if not self._inspect_action.wait_for_server(timeout_sec=1.0):
            return {"ok": False, "message": "Inspection action server unavailable."}
        goal = InspectGreenhouse.Goal()
        goal.target_aisle = int(target_aisle)
        goal.reset_observations = bool(reset_observations)
        self._inspect_action.send_goal_async(goal)
        return {"ok": True, "target_aisle": int(target_aisle)}

    def publish_manual_cmd(self, linear: float, angular: float) -> dict:
        msg = Twist()
        msg.linear.x = max(-0.5, min(0.95, float(linear)))
        msg.angular.z = max(-1.85, min(1.85, float(angular)))
        self._manual_pub.publish(msg)
        return {"ok": True}

    def _start_http_server(self) -> ThreadingHTTPServer:
        node = self

        class BridgeHandler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, fmt: str, *args) -> None:
                return

            def _send_json(self, payload: dict, status: int = HTTPStatus.OK) -> None:
                body = json.dumps(payload).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def _read_json_body(self) -> dict:
                length = int(self.headers.get("Content-Length", "0"))
                if length <= 0:
                    return {}
                raw = self.rfile.read(length)
                return json.loads(raw.decode("utf-8"))

            def do_GET(self) -> None:
                path = self.path.split("?", 1)[0]

                if path == "/api/state":
                    body = node.snapshot_json().encode("utf-8")
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "application/json; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if path == "/api/stream":
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "text/event-stream; charset=utf-8")
                    self.send_header("Cache-Control", "no-cache")
                    self.send_header("Connection", "keep-alive")
                    self.end_headers()
                    try:
                        while rclpy.ok():
                            chunk = f"data: {node.snapshot_json()}\n\n".encode("utf-8")
                            self.wfile.write(chunk)
                            self.wfile.flush()
                            time.sleep(0.066)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        return
                    return

                rel = "index.html" if path in ("", "/") else path.lstrip("/")
                safe_path = os.path.normpath(os.path.join(node._web_dir, rel))
                if not safe_path.startswith(node._web_dir) or not os.path.isfile(safe_path):
                    self.send_error(HTTPStatus.NOT_FOUND, "Not found")
                    return

                mime, _ = mimetypes.guess_type(safe_path)
                with open(safe_path, "rb") as f:
                    data = f.read()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", (mime or "application/octet-stream") + "; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                self.wfile.write(data)

            def do_POST(self) -> None:
                path = self.path.split("?", 1)[0]
                try:
                    data = self._read_json_body()
                except Exception as exc:
                    self._send_json({"ok": False, "message": str(exc)}, HTTPStatus.BAD_REQUEST)
                    return

                if path == "/api/mode":
                    result = node.set_control_mode(
                        str(data.get("mode", "")),
                        str(data.get("strategy", "")),
                    )
                    self._send_json(result)
                elif path == "/api/obstacle":
                    result = node.manage_obstacle(
                        str(data.get("action", "add")),
                        float(data.get("x", 0.0)),
                        float(data.get("y", 0.0)),
                        float(data.get("radius", 0.0)),
                        str(data.get("obstacle_type", "crate")),
                    )
                    self._send_json(result)
                elif path == "/api/event":
                    result = node.trigger_event(
                        str(data.get("event_type", "")),
                        float(data.get("x", 0.0)),
                        float(data.get("y", 0.0)),
                        int(data.get("plant_id", 0)),
                    )
                    self._send_json(result)
                elif path == "/api/inspect":
                    result = node.dispatch_inspection(
                        int(data.get("target_aisle", 0)),
                        bool(data.get("reset_observations", False)),
                    )
                    self._send_json(result)
                elif path == "/api/cmd_vel":
                    result = node.publish_manual_cmd(
                        float(data.get("linear", 0.0)),
                        float(data.get("angular", 0.0)),
                    )
                    self._send_json(result)
                else:
                    self._send_json({"ok": False, "message": "Unknown endpoint"}, HTTPStatus.NOT_FOUND)

        ThreadingHTTPServer.allow_reuse_address = True
        server = ThreadingHTTPServer((self._host, self._port), BridgeHandler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        return server

    def destroy_node(self) -> bool:
        try:
            self._server.shutdown()
            self._server.server_close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WebBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
