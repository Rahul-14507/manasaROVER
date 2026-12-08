"""ROVER IIIT-B - continuous AprilTag navigation + diagnostics.

Runs on the Arduino Uno Q Linux side (Arduino App Lab).
Camera: /dev/video2 (Logitech C270)

Live camera stream:
  Browser: http://127.0.0.1:8080/video
  On the Uno Q desktop shell: mpv --profile=low-latency http://127.0.0.1:8080/video
  If mpv is unavailable: ffplay -fflags nobuffer -flags low_delay http://127.0.0.1:8080/video

The app keeps monitoring when the tag is absent. It does NOT rotate-search blindly:
no tag => cancel/stop motors, keep camera + telemetry alive, wait for tag.
"""

import json
import math
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
from arduino.app_utils import App, Bridge

# ------------------------- CONFIG -------------------------
CAMERA_INDEX = "/dev/video0"
FRAME_W, FRAME_H = 640, 480
CAMERA_HFOV_DEG = 65.0
TAG_SIZE_CM = 15.0
TARGET_TAG_ID = 0
STOP_DISTANCE_CM = 45.0
AIM_TOLERANCE_DEG = 3.0
MAX_DRIVE_STEP_CM = 60.0
MAX_TURN_STEP_DEG = 12.0
MAX_HARD_TURN_DEG = 45.0
SHARP_TURN_DEG = 38.0
BASE_DRIVE_PWM = 140
MIN_DRIVE_PWM = 115
STEER_KP = 3.5
MAX_STEER_PWM = 95
OBSTACLE_STOP_CM = 35.0
OBSTACLE_TURN_DEG = 30.0
TAG_LOST_STOP_S = 1.0
TAG_FRESH_S = 0.45
TAG_COAST_S = 1.8
TAG_CLOSE_COAST_S = 0.6
CAMERA_PORT = 8080
STATUS_PRINT_INTERVAL_S = 2.0
CONSOLE_DIAGNOSTICS = False

# ------------------------- SHARED STATE -------------------------
state_lock = threading.RLock()
bridge_lock = threading.Lock()
command_events = queue.Queue()
state = {
    "mcu_seen": False,
    "imu_ready": False,
    "relay_on": False,
    "telemetry_time": 0.0,
    "distance_cm": None,
    "yaw_deg": None,
    "left_cm": None,
    "center_cm": None,
    "right_cm": None,
    "motion_state": None,
    "left_ticks": None,
    "right_ticks": None,
    "left_rpm": None,
    "right_rpm": None,
    "rpm_time": 0.0,
    "camera_ok": False,
    "camera_time": 0.0,
    "tag_id": None,
    "tag_bearing": None,
    "tag_distance": None,
    "tag_target_yaw": None,
    "tag_time": 0.0,
    "nav_state": "WAITING_TAG",
    "nav_target_yaw": None,
    "nav_target_distance": None,
    "last_event": "",
}
frame_lock = threading.Lock()
latest_jpeg = None
latest_frame = None
camera_stop = threading.Event()
app_started = False


def on_evt(line: str):
    """Parse periodic telemetry separately from command completion events."""
    line = (line or "").strip()
    if not line:
        return
    now = time.monotonic()
    parts = line.split(',')
    try:
        with state_lock:
            state["mcu_seen"] = True
            state["last_event"] = line
            if line == "iMPU6500_READY":
                state["imu_ready"] = True
            elif line == "iMPU6500_NOT_FOUND":
                state["imu_ready"] = False
            elif line == "iRELAY,ON":
                state["relay_on"] = True
            elif line == "iRELAY,OFF":
                state["relay_on"] = False
            elif parts[0] == "o" and len(parts) >= 7:
                state["distance_cm"] = float(parts[1])
                state["yaw_deg"] = float(parts[2])
                state["left_cm"] = int(float(parts[3]))
                state["center_cm"] = int(float(parts[4]))
                state["right_cm"] = int(float(parts[5]))
                state["motion_state"] = int(parts[6])
                if len(parts) >= 8:
                    state["imu_ready"] = (parts[7].strip() == "1")
                elif abs(state["yaw_deg"]) > 0.001:
                    state["imu_ready"] = True
                if len(parts) >= 9:
                    state["relay_on"] = (parts[8].strip() == "1")
                state["telemetry_time"] = now
            elif parts[0].startswith("e"):
                if parts[0] == "e" and len(parts) >= 3:
                    state["left_ticks"] = int(parts[1])
                    state["right_ticks"] = int(parts[2])
                elif len(parts[0]) > 1 and len(parts) >= 2:
                    state["left_ticks"] = int(parts[0][1:])
                    state["right_ticks"] = int(parts[1])
            elif parts[0].startswith("w"):
                if parts[0] == "w" and len(parts) >= 3:
                    state["left_rpm"] = float(parts[1])
                    state["right_rpm"] = float(parts[2])
                    state["rpm_time"] = now
                elif len(parts[0]) > 1 and len(parts) >= 2:
                    state["left_rpm"] = float(parts[0][1:])
                    state["right_rpm"] = float(parts[1])
                    state["rpm_time"] = now
    except (ValueError, IndexError):
        pass

    # Keep diagnostic output visible, but don't flood the shell with 10 Hz 'o' packets.
    if not line.startswith("o,"):
        print("MCU:", line, flush=True)
    if line.startswith(("t", "d", "z", "k", "ERROR")):
        command_events.put(line)


Bridge.provide("evt", on_evt)


def send(cmd: str):
    with bridge_lock:
        Bridge.call("cmd", cmd)


def clear_command_events():
    while True:
        try:
            command_events.get_nowait()
        except queue.Empty:
            return


def wrap_angle_180(deg: float) -> float:
    return ((float(deg) + 180.0) % 360.0) - 180.0


def snapshot():
    with state_lock:
        return dict(state)


def status_payload():
    now = time.monotonic()
    s = snapshot()
    tele_age = round(now - s["telemetry_time"], 2) if s["telemetry_time"] else None
    tag_age = round(now - s["tag_time"], 2) if s["tag_time"] else None
    cam_age = round(now - s["camera_time"], 2) if s["camera_time"] else None
    rpm_age = round(now - s["rpm_time"], 2) if s["rpm_time"] else None
    yaw_err = None
    if s["yaw_deg"] is not None and s["nav_target_yaw"] is not None:
        yaw_err = round(wrap_angle_180(s["nav_target_yaw"] - s["yaw_deg"]), 2)
    s.update({
        "telemetry_age_s": tele_age,
        "tag_age_s": tag_age,
        "camera_age_s": cam_age,
        "rpm_age_s": rpm_age,
        "yaw_error_deg": yaw_err,
        "telemetry_fresh": tele_age is not None and tele_age < 0.8,
        "tag_fresh": tag_age is not None and tag_age < TAG_FRESH_S,
        "tag_coasting": tag_age is not None and TAG_FRESH_S <= tag_age < TAG_COAST_S,
    })
    return s


def sensor_label(name, value, age, fresh):
    if not fresh or value is None:
        return f"{name}: STALE/NO DATA"
    if value >= 300:
        return f"{name}: LIVE >=300 cm (no echo / beyond range)"
    return f"{name}: LIVE {value} cm"


def print_diagnostics():
    s = snapshot()
    now = time.monotonic()
    tele_age = now - s["telemetry_time"] if s["telemetry_time"] else 999
    fresh = tele_age < 0.7
    cam_age = now - s["camera_time"] if s["camera_time"] else 999
    rpm_fresh = now - s["rpm_time"] < 2.5 if s["rpm_time"] else False
    print("\n========== ROVER LIVE STATUS ==========")
    print(f"MCU bridge       : {'ONLINE' if s['mcu_seen'] else 'WAITING'}")
    print(f"MPU6500          : {'READY' if s['imu_ready'] and fresh else ('STALE' if s['imu_ready'] else 'NOT CONFIRMED')}")
    print(f"Yaw              : {s['yaw_deg']:.2f} deg" if fresh and s['yaw_deg'] is not None else "Yaw              : NO FRESH DATA")
    print(f"Telemetry age    : {tele_age:.2f} s")
    print(sensor_label("Left ultrasonic", s["left_cm"], tele_age, fresh))
    print(sensor_label("Center ultrasonic", s["center_cm"], tele_age, fresh))
    print(sensor_label("Right ultrasonic", s["right_cm"], tele_age, fresh))
    print(f"Encoders ticks   : L={s['left_ticks']}  R={s['right_ticks']}")
    if rpm_fresh:
        print(f"Wheel RPM        : L={s['left_rpm']:.1f}  R={s['right_rpm']:.1f}")
    else:
        print("Wheel RPM        : waiting for first RPM report")
    print(f"Camera           : {'LIVE' if s['camera_ok'] and cam_age < 1.0 else 'NO FRAMES'} ({cam_age:.2f}s old)")
    if s["tag_time"] and now - s["tag_time"] < 0.7:
        print(f"AprilTag         : ID={s['tag_id']} bearing={s['tag_bearing']:.1f} deg distance={s['tag_distance']:.1f} cm")
    else:
        print("AprilTag         : NOT CURRENTLY VISIBLE")
    print("=======================================\n", flush=True)


# ------------------------- CAMERA + TAG DETECTION -------------------------
FX = (FRAME_W / 2.0) / math.tan(math.radians(CAMERA_HFOV_DEG / 2.0))
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
params = cv2.aruco.DetectorParameters()
detector = cv2.aruco.ArucoDetector(dictionary, params)


def camera_worker():
    global latest_jpeg, latest_frame
    cap = None
    while not camera_stop.is_set():
        if cap is None or not cap.isOpened():
            if cap is not None:
                cap.release()
            cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if not cap.isOpened():
                with state_lock:
                    state["camera_ok"] = False
                print(f"CAMERA: cannot open {CAMERA_INDEX}; retrying", flush=True)
                time.sleep(2)
                continue
            print(f"CAMERA: opened {CAMERA_INDEX} at {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}", flush=True)

        ok, frame = cap.read()
        if not ok or frame is None:
            with state_lock:
                state["camera_ok"] = False
            time.sleep(0.1)
            continue

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detector.detectMarkers(gray)
        found = False
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            for c, marker_id in zip(corners, ids.flatten()):
                if int(marker_id) != TARGET_TAG_ID:
                    continue
                pts = c.reshape(4, 2)
                cx = float(pts[:, 0].mean())
                side = sum(math.dist(pts[i], pts[(i + 1) % 4]) for i in range(4)) / 4.0
                if side < 5:
                    continue
                bearing = math.degrees(math.atan((cx - FRAME_W / 2.0) / FX))
                distance = TAG_SIZE_CM * FX / side
                with state_lock:
                    yaw_now = state["yaw_deg"]
                    state["tag_id"] = int(marker_id)
                    state["tag_bearing"] = bearing
                    state["tag_distance"] = distance
                    state["tag_target_yaw"] = (
                        wrap_angle_180(yaw_now - bearing)
                        if yaw_now is not None
                        else None
                    )
                    state["tag_time"] = time.monotonic()
                cv2.putText(frame, f"ID {marker_id}  {bearing:+.1f} deg  {distance:.0f} cm", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
                found = True
                break
        if not found:
            with state_lock:
                # Leave last observation timestamp unchanged; navigation detects it as stale.
                pass
            cv2.putText(frame, "TARGET TAG NOT VISIBLE - MOTORS STOP", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)

        cv2.putText(frame, f"Camera {FRAME_W}x{FRAME_H} | Target ID {TARGET_TAG_ID}", (10, FRAME_H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        ok_jpg, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
        if ok_jpg:
            with frame_lock:
                latest_jpeg = encoded.tobytes()
                latest_frame = frame
        with state_lock:
            state["camera_ok"] = True
            state["camera_time"] = time.monotonic()
    if cap is not None:
        cap.release()


# ------------------------- HTTP DASHBOARD + MJPEG VIEWER -------------------------
DASHBOARD_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>ROVER IIIT-B Live Dashboard</title>
  <style>
    :root {
      --bg: #0d1117;
      --card: #161b22;
      --border: #30363d;
      --text: #e6edf3;
      --muted: #8b949e;
      --ok: #2ea043;
      --warn: #d29922;
      --bad: #f85149;
      --accent: #58a6ff;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      padding: 16px;
      font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
      background: var(--bg);
      color: var(--text);
    }
    header {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 14px;
      flex-wrap: wrap;
      gap: 8px;
    }
    h1 { margin: 0; font-size: 1.25rem; }
    .pill {
      padding: 4px 10px;
      border-radius: 999px;
      font-size: 0.8rem;
      font-weight: 600;
      background: var(--card);
      border: 1px solid var(--border);
    }
    .ok { color: #3fb950; border-color: var(--ok); }
    .warn { color: #e3b341; border-color: var(--warn); }
    .bad { color: #ff7b72; border-color: var(--bad); }
    .layout {
      display: grid;
      grid-template-columns: minmax(320px, 640px) 1fr;
      gap: 16px;
      align-items: start;
    }
    @media (max-width: 960px) {
      .layout { grid-template-columns: 1fr; }
    }
    .card {
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 12px 14px;
    }
    .video-wrap img {
      width: 100%;
      height: auto;
      display: block;
      border-radius: 6px;
      background: #000;
    }
    .grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(230px, 1fr));
      gap: 12px;
    }
    h2 {
      margin: 0 0 8px 0;
      font-size: 0.9rem;
      text-transform: uppercase;
      letter-spacing: 0.04em;
      color: var(--accent);
    }
    table { width: 100%; border-collapse: collapse; font-size: 0.88rem; }
    td { padding: 4px 0; border-bottom: 1px solid #21262d; }
    td:first-child { color: var(--muted); }
    td:last-child { text-align: right; font-family: ui-monospace, Consolas, monospace; font-weight: 600; }
    tr:last-child td { border-bottom: none; }
  </style>
</head>
<body>
  <header>
    <h1>ROVER IIIT-B &mdash; Live Telemetry</h1>
    <div style="display:flex; gap:8px; flex-wrap:wrap;">
      <span id="pill-nav" class="pill">--</span>
      <span id="pill-imu" class="pill">IMU: --</span>
      <span id="pill-relay" class="pill">RELAY: --</span>
      <span id="pill-cam" class="pill">CAM: --</span>
    </div>
  </header>
  <div class="layout">
    <div class="card video-wrap">
      <h2>Camera Feed (/video)</h2>
      <img src="/video" alt="Rover Camera Stream" />
    </div>
    <div class="grid">
      <div class="card">
        <h2>Navigation &amp; IMU</h2>
        <table>
          <tr><td>Nav State</td><td id="nav_state">--</td></tr>
          <tr><td>IMU Yaw</td><td id="yaw_deg">--</td></tr>
          <tr><td>Target Yaw</td><td id="nav_target_yaw">--</td></tr>
          <tr><td>Yaw Error</td><td id="yaw_error_deg">--</td></tr>
          <tr><td>Motion State</td><td id="motion_state">--</td></tr>
          <tr><td>MCU Distance</td><td id="distance_cm">--</td></tr>
        </table>
      </div>
      <div class="card">
        <h2>AprilTag (ID 0)</h2>
        <table>
          <tr><td>Visibility</td><td id="tag_vis">--</td></tr>
          <tr><td>Tag ID</td><td id="tag_id">--</td></tr>
          <tr><td>Bearing</td><td id="tag_bearing">--</td></tr>
          <tr><td>Distance</td><td id="tag_distance">--</td></tr>
          <tr><td>Target Yaw</td><td id="tag_target_yaw">--</td></tr>
          <tr><td>Tag Age</td><td id="tag_age_s">--</td></tr>
        </table>
      </div>
      <div class="card">
        <h2>Ultrasonics</h2>
        <table>
          <tr><td>Left</td><td id="left_cm">--</td></tr>
          <tr><td>Center</td><td id="center_cm">--</td></tr>
          <tr><td>Right</td><td id="right_cm">--</td></tr>
          <tr><td>Telemetry Age</td><td id="telemetry_age_s">--</td></tr>
        </table>
      </div>
      <div class="card">
        <h2>Encoders &amp; System</h2>
        <table>
          <tr><td>Ticks (L / R)</td><td id="ticks">--</td></tr>
          <tr><td>RPM (L / R)</td><td id="rpm">--</td></tr>
          <tr><td>MCU Bridge</td><td id="mcu_seen">--</td></tr>
          <tr><td>Camera Age</td><td id="camera_age_s">--</td></tr>
          <tr><td>Last Event</td><td id="last_event">--</td></tr>
        </table>
      </div>
    </div>
  </div>
  <script>
    const fmt = (v, unit = "", dec = 1) =>
      v === null || v === undefined ? "--" : `${Number(v).toFixed(dec)}${unit}`;
    const fmtSonar = (v) =>
      v === null || v === undefined ? "--" : (v >= 300 ? ">=300 cm" : `${v} cm`);
    const motionLabel = (m) =>
      m === 0 ? "IDLE (0)" : m === 1 ? "TURN (1)" : m === 2 ? "DRIVE (2)" : "--";

    function setPill(id, text, cls) {
      const el = document.getElementById(id);
      el.textContent = text;
      el.className = "pill " + cls;
    }

    async function poll() {
      try {
        const r = await fetch("/status", { cache: "no-store" });
        const d = await r.json();

        const navCls = d.nav_state === "IMU_TRACKING" || d.nav_state === "ARRIVED"
          ? "ok" : (d.nav_state === "IMU_COASTING" ? "warn" : "bad");
        setPill("pill-nav", `NAV: ${d.nav_state || "--"}`, navCls);
        setPill("pill-imu", `IMU: ${d.imu_ready ? "READY" : "NOT READY"}`, d.imu_ready ? "ok" : "bad");
        setPill("pill-relay", `RELAY: ${d.relay_on ? "ON" : "OFF"}`, d.relay_on ? "ok" : "");
        setPill("pill-cam", `CAM: ${d.camera_ok ? "LIVE" : "DOWN"}`, d.camera_ok ? "ok" : "bad");

        document.getElementById("nav_state").textContent = d.nav_state || "--";
        document.getElementById("yaw_deg").textContent = fmt(d.yaw_deg, " deg", 2);
        document.getElementById("nav_target_yaw").textContent = fmt(d.nav_target_yaw, " deg", 2);
        document.getElementById("yaw_error_deg").textContent = fmt(d.yaw_error_deg, " deg", 2);
        document.getElementById("motion_state").textContent = motionLabel(d.motion_state);
        document.getElementById("distance_cm").textContent = fmt(d.distance_cm, " cm", 1);

        const tagVis = d.tag_fresh ? "LIVE" : (d.tag_coasting ? "COAST (IMU)" : "NOT VISIBLE");
        document.getElementById("tag_vis").textContent = tagVis;
        document.getElementById("tag_id").textContent = d.tag_id ?? "--";
        document.getElementById("tag_bearing").textContent = fmt(d.tag_bearing, " deg", 1);
        document.getElementById("tag_distance").textContent = fmt(d.tag_distance, " cm", 1);
        document.getElementById("tag_target_yaw").textContent = fmt(d.tag_target_yaw, " deg", 2);
        document.getElementById("tag_age_s").textContent = fmt(d.tag_age_s, " s", 2);

        document.getElementById("left_cm").textContent = fmtSonar(d.left_cm);
        document.getElementById("center_cm").textContent = fmtSonar(d.center_cm);
        document.getElementById("right_cm").textContent = fmtSonar(d.right_cm);
        document.getElementById("telemetry_age_s").textContent = fmt(d.telemetry_age_s, " s", 2);

        const lt = d.left_ticks ?? "--", rt = d.right_ticks ?? "--";
        document.getElementById("ticks").textContent = `${lt} / ${rt}`;
        const lr = d.left_rpm !== null && d.left_rpm !== undefined ? Number(d.left_rpm).toFixed(1) : "--";
        const rr = d.right_rpm !== null && d.right_rpm !== undefined ? Number(d.right_rpm).toFixed(1) : "--";
        document.getElementById("rpm").textContent = `${lr} / ${rr}`;
        document.getElementById("mcu_seen").textContent = d.mcu_seen ? "ONLINE" : "WAITING";
        document.getElementById("camera_age_s").textContent = fmt(d.camera_age_s, " s", 2);
        document.getElementById("last_event").textContent = d.last_event || "--";
      } catch (e) {
        setPill("pill-cam", "DASHBOARD DISCONNECTED", "bad");
      }
    }
    poll();
    setInterval(poll, 200);
  </script>
</body>
</html>
"""


class StreamHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/":
            body = DASHBOARD_HTML.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path == "/status":
            body = json.dumps(status_payload(), default=str).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path != "/video":
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Age", "0")
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Pragma", "no-cache")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while not camera_stop.is_set():
                with frame_lock:
                    data = latest_jpeg
                if data:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(data)).encode() + b"\r\n\r\n" + data + b"\r\n")
                time.sleep(0.04)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def log_message(self, fmt, *args):
        return


def stream_server_worker():
    try:
        server = ThreadingHTTPServer(("0.0.0.0", CAMERA_PORT), StreamHandler)
        server.daemon_threads = True
        print(f"WEB DASHBOARD : http://127.0.0.1:{CAMERA_PORT}/", flush=True)
        print(f"CAMERA STREAM : http://127.0.0.1:{CAMERA_PORT}/video", flush=True)
        print(f"STATUS JSON   : http://127.0.0.1:{CAMERA_PORT}/status", flush=True)
        server.serve_forever(poll_interval=0.5)
    except OSError as exc:
        print(f"CAMERA STREAM SERVER ERROR: {exc}", flush=True)


# ------------------------- MOTOR / NAVIGATION -------------------------
def wait_for_result(prefixes, timeout_s, abort_if_tag_lost=False):
    deadline = time.monotonic() + timeout_s
    last_tag_seen = time.monotonic()
    while time.monotonic() < deadline:
        s = snapshot()
        if s["tag_time"] and time.monotonic() - s["tag_time"] < 0.6:
            last_tag_seen = time.monotonic()
        if abort_if_tag_lost and time.monotonic() - last_tag_seen > TAG_LOST_STOP_S:
            send("x")
            print("NAV: target lost during movement; motors stopped", flush=True)
            return None
        try:
            line = command_events.get(timeout=0.1)
        except queue.Empty:
            continue
        if line.startswith(prefixes):
            return line
    send("x")
    return None


def do_turn(direction, degrees, max_deg=MAX_HARD_TURN_DEG, abort_if_tag_lost=True):
    degrees = max(1.0, min(float(degrees), max_deg))
    clear_command_events()
    send(f"t{direction}{degrees:.1f}")
    line = wait_for_result(("tDONE", "tERROR"), 10.0, abort_if_tag_lost=abort_if_tag_lost)
    if line is None:
        print("NAV: turn aborted or timed out", flush=True)
        return False
    print("TURN RESULT:", line, flush=True)
    return line.startswith("tDONE,TARGET_REACHED")


def do_drive(cm):
    clear_command_events()
    send(f"dF{cm:.1f}")
    line = wait_for_result(("dDONE", "dERROR"), 65.0, abort_if_tag_lost=True)
    if line is None:
        print("NAV: drive aborted or timed out", flush=True)
        return "NO_REPLY"
    print("DRIVE RESULT:", line, flush=True)
    parts = line.split(',')
    return parts[1] if len(parts) > 1 else "UNKNOWN"


def set_nav_state(nav_state, target_yaw=None, target_dist=None):
    with state_lock:
        prev = state["nav_state"]
        state["nav_state"] = nav_state
        state["nav_target_yaw"] = target_yaw
        state["nav_target_distance"] = target_dist
    if prev != nav_state:
        print(f"NAV STATE: {nav_state}", flush=True)


def navigation_worker():
    print("NAV: waiting for AprilTag; motors remain stopped until target is visible", flush=True)
    last_stop_sent = 0.0
    was_tracking = False
    locked_target_yaw = None
    locked_distance = None

    while not camera_stop.is_set():
        s = snapshot()
        now = time.monotonic()

        tag_age = (now - s["tag_time"]) if s["tag_time"] else 999.0
        tag_fresh = tag_age < TAG_FRESH_S
        coast_limit = (
            TAG_CLOSE_COAST_S
            if (locked_distance is not None and locked_distance < 70.0)
            else TAG_COAST_S
        )
        tag_coasting = (not tag_fresh) and was_tracking and (tag_age < coast_limit)

        if not tag_fresh and not tag_coasting:
            was_tracking = False
            locked_target_yaw = None
            locked_distance = None
            set_nav_state("WAITING_TAG")
            if now - last_stop_sent > 0.5:
                send("x")
                last_stop_sent = now
            time.sleep(0.08)
            continue

        if tag_fresh:
            was_tracking = True
            bearing = float(s["tag_bearing"])
            distance = float(s["tag_distance"])
            locked_distance = distance
            if s["tag_target_yaw"] is not None:
                locked_target_yaw = float(s["tag_target_yaw"])
            elif s["yaw_deg"] is not None:
                locked_target_yaw = wrap_angle_180(float(s["yaw_deg"]) - bearing)

            if distance <= STOP_DISTANCE_CM:
                if s["motion_state"] != 0 or s["nav_state"] != "ARRIVED":
                    send("x")
                was_tracking = False
                set_nav_state("ARRIVED", locked_target_yaw, distance)
                time.sleep(0.4)
                continue
        else:
            bearing = float(s["tag_bearing"]) if s["tag_bearing"] is not None else 0.0
            distance = locked_distance if locked_distance is not None else 100.0

        # Check for close front obstacle while tracking the tag
        telemetry_fresh = s["telemetry_time"] and (now - s["telemetry_time"] < 0.8)
        center_cm = s["center_cm"]
        if telemetry_fresh and center_cm is not None and center_cm <= OBSTACLE_STOP_CM:
            send("x")
            was_tracking = False
            set_nav_state("OBSTACLE_TURN", locked_target_yaw, distance)
            left_cm = s["left_cm"] if s["left_cm"] is not None else 0
            right_cm = s["right_cm"] if s["right_cm"] is not None else 0
            avoid_dir = "L" if left_cm >= right_cm else "R"
            print(
                f"NAV: obstacle at {center_cm} cm (L={left_cm}, R={right_cm}); "
                f"backing up slightly & hard turn {avoid_dir} {OBSTACLE_TURN_DEG:.0f} deg",
                flush=True,
            )
            send("c-185,-185")
            time.sleep(0.25)
            send("x")
            do_turn(avoid_dir, OBSTACLE_TURN_DEG, max_deg=MAX_HARD_TURN_DEG, abort_if_tag_lost=False)
            time.sleep(0.15)
            continue

        # Urgent/sharp bearing error on a fresh frame: stop and make a hard pivot turn
        if tag_fresh and abs(bearing) >= SHARP_TURN_DEG:
            send("x")
            was_tracking = False
            set_nav_state("SHARP_TURN", locked_target_yaw, distance)
            direction = "R" if bearing > 0 else "L"
            print(f"NAV: sharp bearing {bearing:+.1f} deg; hard turn {direction}", flush=True)
            if not do_turn(direction, abs(bearing), max_deg=MAX_HARD_TURN_DEG, abort_if_tag_lost=True):
                send("x")
                time.sleep(0.2)
            continue

        # IMU-guided continuous tracking (holds locked_target_yaw through vibration frame drops)
        if s["imu_ready"] and locked_target_yaw is not None:
            set_nav_state(
                "IMU_TRACKING" if tag_fresh else "IMU_COASTING",
                locked_target_yaw,
                distance,
            )
            if tag_fresh or s["motion_state"] != 2:
                rem_cm = max(10.5, min(MAX_DRIVE_STEP_CM, (distance - STOP_DISTANCE_CM) + 10.0))
                send(f"dG{rem_cm:.1f},{locked_target_yaw:.2f}")
            time.sleep(0.10)
            continue

        # Fallback if IMU is unavailable: direct differential PWM on fresh frames only
        if tag_fresh:
            set_nav_state("PWM_TRACKING", None, distance)
            base_pwm = BASE_DRIVE_PWM if distance > 70.0 else MIN_DRIVE_PWM
            steer = max(-MAX_STEER_PWM, min(MAX_STEER_PWM, int(round(STEER_KP * bearing))))
            left_pwm = max(0, min(220, base_pwm + steer))
            right_pwm = max(0, min(220, base_pwm - steer))
            send(f"c{left_pwm},{right_pwm}")
        else:
            send("x")
        time.sleep(0.08)


def monitor_worker():
    last_print = 0.0
    last_encoder_poll = 0.0
    while not camera_stop.is_set():
        now = time.monotonic()
        if now - last_encoder_poll >= 1.0:
            try:
                send("e")
            except Exception:
                pass
            last_encoder_poll = now
        if CONSOLE_DIAGNOSTICS and now - last_print >= STATUS_PRINT_INTERVAL_S:
            print_diagnostics()
            last_print = now
        time.sleep(0.1)


def start_app_once():
    global app_started
    if app_started:
        return
    app_started = True
    print("ROVER APP: starting continuous diagnostics + AprilTag navigation", flush=True)
    try:
        send("h20000")
        send("w1000")
        send("x")
    except Exception as exc:
        print("MCU command startup warning:", exc, flush=True)
    threading.Thread(target=camera_worker, daemon=True, name="camera").start()
    threading.Thread(target=stream_server_worker, daemon=True, name="camera-stream").start()
    threading.Thread(target=monitor_worker, daemon=True, name="monitor").start()
    threading.Thread(target=navigation_worker, daemon=True, name="navigation").start()


def loop():
    start_app_once()
    time.sleep(0.2)


App.run(user_loop=loop)
