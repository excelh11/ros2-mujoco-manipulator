"""Small web dashboard for the mobile manipulator.

Everything runs on the Python standard library: http.server serves a single page and a JSON
state endpoint, and rclpy runs in a background thread. The page shows where the robot is, what
the arm is doing and what the last task status was, and it can post a natural language
instruction to /task_manager/instruction.

    ros2 run mm_task_planner web_dashboard --port 8080
    # then open http://localhost:8080
"""

import argparse
import json
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

ARM_JOINTS = [f"arm_joint_{index}" for index in range(1, 7)]

PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>Mobile manipulator dashboard</title>
<style>
  :root { color-scheme: dark; }
  body { margin: 0; font-family: system-ui, sans-serif; background: #10141c; color: #e7ecf5; }
  header { padding: 20px 24px; border-bottom: 1px solid #223047; background: #151b26; }
  h1 { margin: 0; font-size: 20px; letter-spacing: 0.02em; }
  main { padding: 24px; display: grid; gap: 20px; grid-template-columns: repeat(auto-fit, minmax(300px, 1fr)); }
  section { background: #151b26; border: 1px solid #223047; border-radius: 12px; padding: 18px; }
  h2 { margin: 0 0 12px; font-size: 14px; text-transform: uppercase; letter-spacing: 0.08em; color: #8fa3bf; }
  .value { font-size: 26px; font-variant-numeric: tabular-nums; }
  .row { display: flex; justify-content: space-between; padding: 4px 0; border-bottom: 1px solid #1d2737; }
  .row:last-child { border-bottom: none; }
  .action { background: #f28e2b; color: #10141c; border: none; border-radius: 8px; padding: 12px 18px;
            font-weight: 600; cursor: pointer; }
  input { width: 100%; box-sizing: border-box; padding: 12px; border-radius: 8px; border: 1px solid #2b3a52;
          background: #0f1420; color: #e7ecf5; margin-bottom: 10px; }
  .status { min-height: 48px; padding: 12px; border-radius: 8px; background: #0f1420; border: 1px solid #2b3a52;
            font-size: 14px; }
  .muted { color: #8fa3bf; font-size: 13px; }
</style>
</head>
<body>
<header><h1>Mobile manipulator dashboard</h1></header>
<main>
  <section>
    <h2>Base pose</h2>
    <div class="value" id="pose">-</div>
    <div class="row"><span class="muted">linear velocity</span><span id="speed">-</span></div>
    <div class="row"><span class="muted">odometry frame</span><span id="odom-frame">-</span></div>
  </section>
  <section>
    <h2>Arm joints</h2>
    <div id="joints"></div>
  </section>
  <section>
    <h2>Task status</h2>
    <div class="status" id="status">waiting for a status message</div>
  </section>
  <section>
    <h2>Instruction</h2>
    <input id="instruction" placeholder="pick up a box and place it on the drop table" />
    <button class="action" id="send">Send instruction</button>
    <p class="muted">The text is published on /task_manager/instruction and planned by llm_task_manager.</p>
  </section>
</main>
<script>
async function refresh() {
  try {
    const response = await fetch('state');
    const state = await response.json();
    document.getElementById('pose').textContent = state.pose;
    document.getElementById('speed').textContent = state.speed;
    document.getElementById('odom-frame').textContent = state.odom_frame;
    document.getElementById('status').textContent = state.status;
    const joints = document.getElementById('joints');
    joints.innerHTML = state.joints.map(
      (value, index) => `<div class="row"><span class="muted">arm_joint_${index + 1}</span><span>${value}</span></div>`
    ).join('');
  } catch (error) {
    document.getElementById('status').textContent = 'dashboard is not connected to ROS';
  }
}
document.getElementById('send').addEventListener('click', async () => {
  const text = document.getElementById('instruction').value.trim();
  if (!text) return;
  await fetch('command', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ text })
  });
  document.getElementById('instruction').value = '';
});
refresh();
setInterval(refresh, 1000);
</script>
</body>
</html>
"""


class RobotState:
    """Thread-safe snapshot of the robot state that the HTTP handler can read."""

    def __init__(self):
        self.lock = threading.Lock()
        self.pose = (0.0, 0.0, 0.0)
        self.speed = 0.0
        self.odom_frame = "-"
        self.joints = [0.0] * len(ARM_JOINTS)
        self.status = "waiting for a status message"

    def update_odometry(self, msg: Odometry) -> None:
        orientation = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        with self.lock:
            self.pose = (
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                yaw,
            )
            self.speed = msg.twist.twist.linear.x
            self.odom_frame = msg.header.frame_id or "odom"

    def update_joints(self, msg: JointState) -> None:
        positions = dict(zip(msg.name, msg.position))
        with self.lock:
            self.joints = [positions.get(name, 0.0) for name in ARM_JOINTS]

    def update_status(self, msg: String) -> None:
        with self.lock:
            self.status = msg.data

    def as_dict(self) -> dict:
        with self.lock:
            x, y, yaw = self.pose
            return {
                "pose": f"x {x:+.2f} m  y {y:+.2f} m  yaw {yaw:+.2f} rad",
                "speed": f"{self.speed:+.2f} m/s",
                "odom_frame": self.odom_frame,
                "joints": [f"{value:+.3f} rad" for value in self.joints],
                "status": self.status,
            }


class DashboardNode(Node):
    def __init__(self, state: RobotState):
        super().__init__("web_dashboard")
        self.state = state
        self.create_subscription(Odometry, "/odom", self.state.update_odometry, 10)
        self.create_subscription(JointState, "/joint_states", self.state.update_joints, 10)
        self.create_subscription(String, "/task_manager/status", self.state.update_status, 10)
        self.instruction_publisher = self.create_publisher(String, "/task_manager/instruction", 10)

    def send_instruction(self, text: str) -> None:
        self.instruction_publisher.publish(String(data=text))


class DashboardServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address, handler_class, node: DashboardNode, state: RobotState):
        super().__init__(address, handler_class)
        self.node = node
        self.state = state


class DashboardHandler(BaseHTTPRequestHandler):
    server: DashboardServer

    def log_message(self, fmt, *args):  # keep the console quiet
        return

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self.respond(200, "text/html; charset=utf-8", PAGE.encode("utf-8"))
        elif self.path == "/state":
            payload = json.dumps(self.server.state.as_dict()).encode("utf-8")
            self.respond(200, "application/json", payload)
        elif self.path == "/health":
            self.respond(200, "text/plain", b"ok")
        else:
            self.respond(404, "text/plain", b"not found")

    def do_POST(self):
        if self.path != "/command":
            self.respond(404, "text/plain", b"not found")
            return
        length = int(self.headers.get("Content-Length", "0"))
        body = self.rfile.read(length) if length else b"{}"
        try:
            payload = json.loads(body.decode("utf-8"))
            text = str(payload.get("text", "")).strip()
        except (ValueError, UnicodeDecodeError):
            self.respond(400, "application/json", b'{"ok": false, "error": "invalid body"}')
            return

        if not text:
            self.respond(400, "application/json", b'{"ok": false, "error": "empty instruction"}')
            return

        self.server.node.send_instruction(text)
        self.respond(200, "application/json", b'{"ok": true}')

    def respond(self, code: int, content_type: str, body: bytes) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    args, ros_args = parser.parse_known_args(argv)

    rclpy.init(args=ros_args)
    state = RobotState()
    node = DashboardNode(state)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    server = DashboardServer((args.host, args.port), DashboardHandler, node, state)
    print(f"dashboard on http://{args.host}:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
