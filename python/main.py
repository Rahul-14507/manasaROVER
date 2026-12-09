"""ROVER IIIT-B - Hospital Medicine Delivery + AprilTag + Teach-and-Repeat Navigation.

Runs on the Arduino Uno Q Linux side (Arduino App Lab).
Web Dashboard: http://127.0.0.1:8080/
Live MJPEG   : http://127.0.0.1:8080/video
Status JSON  : http://127.0.0.1:8080/status
"""

import json
import math
import os
import queue
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
from arduino.app_utils import App, Bridge

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from navigator import CM_PER_TICK, HospitalMap, PathRecorder, wrap_angle_180

# ------------------------- CONFIG -------------------------
CAMERA_INDEX = "/dev/video0"
FRAME_W, FRAME_H = 640, 480
CAMERA_HFOV_DEG = 65.0
TAG_SIZE_CM = 15.0
TARGET_TAG_ID = 0
STOP_DISTANCE_CM = 45.0
ALIGN_TOLERANCE_DEG = 4.5
AUTO_DOCK_MIN_TRAVEL_CM = 15.0
MAX_DRIVE_STEP_CM = 60.0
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
MANUAL_HEARTBEAT_TIMEOUT_S = 0.55
CAMERA_PORT = 8080
STATUS_PRINT_INTERVAL_S = 2.0
CONSOLE_DIAGNOSTICS = False

MAP_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hospital_map.json")

# ------------------------- SHARED STATE -------------------------
state_lock = threading.RLock()
bridge_lock = threading.Lock()
manual_lock = threading.Lock()
command_events = queue.Queue()

hospital_map = HospitalMap(MAP_PATH)
recorder = PathRecorder()

delivery_abort = threading.Event()

state = {
    "mode": "MANUAL",  # MANUAL | TAG_FOLLOW | DELIVERING | RECORD_PREP | RECORD_DOCKING
    "mcu_seen": False,
    "imu_ready": False,
    "relay_on": False,
    "lock_locked": True,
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
    "active_target_tag_id": None,
    "last_known_tag_id": 0,
    "visible_tags": {},
    "tag_streaks": {},
    "tag_id": None,
    "tag_bearing": None,
    "tag_distance": None,
    "tag_target_yaw": None,
    "tag_time": 0.0,
    "nav_state": "MANUAL_IDLE",
    "nav_target_yaw": None,
    "nav_target_distance": None,
    "auto_dock_next": True,
    "record_phase": "IDLE",  # IDLE | PRE_DOCKING | RECORDING | AUTO_DOCKING | READY_TO_SAVE
    "record_from_tag": None,
    "record_target_tag": None,
    "record_started_at": 0.0,
    "pending_save_edge": None,
    "delivery_dest_tag": None,
    "delivery_status": "IDLE",
    "delivery_path": [],
    "delivery_step": "",
    "last_event": "",
}

manual_ctrl = {
    "action": "stop",
    "speed": 150,
    "dir": 0,  # +1 fwd/arc, -1 rev, 0 spot turn/idle
    "hold_yaw": None,
    "last_time": 0.0,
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
    parts = line.split(",")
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
                    state["imu_ready"] = parts[7].strip() == "1"
                elif abs(state["yaw_deg"]) > 0.001:
                    state["imu_ready"] = True
                if len(parts) >= 9:
                    state["relay_on"] = parts[8].strip() == "1"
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

            if recorder.active and (parts[0] == "o" or parts[0].startswith("e")):
                recorder.update(
                    state["left_ticks"],
                    state["right_ticks"],
                    state["yaw_deg"],
                    manual_ctrl["dir"],
                )
    except (ValueError, IndexError):
        pass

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
    vis_list = [
        {
            "id": v["id"],
            "bearing": round(v["bearing"], 1),
            "distance": round(v["distance"], 1),
            "age_s": round(now - v["time"], 2),
        }
        for v in s.get("visible_tags", {}).values()
        if (now - v["time"]) < 1.0
    ]
    vis_list.sort(key=lambda x: x["distance"])
    s.update(
        {
            "telemetry_age_s": tele_age,
            "tag_age_s": tag_age,
            "camera_age_s": cam_age,
            "rpm_age_s": rpm_age,
            "yaw_error_deg": yaw_err,
            "telemetry_fresh": tele_age is not None and tele_age < 0.8,
            "tag_fresh": tag_age is not None and tag_age < TAG_FRESH_S,
            "tag_coasting": tag_age is not None and TAG_FRESH_S <= tag_age < TAG_COAST_S,
            "visible_tags_list": vis_list,
            "recording": recorder.status(),
            "map": hospital_map.summary(),
        }
    )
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
    print("\n========== ROVER LIVE STATUS ==========")
    print(f"Mode             : {s['mode']} ({s['nav_state']})")
    print(f"MCU bridge       : {'ONLINE' if s['mcu_seen'] else 'WAITING'}")
    print(f"Yaw              : {s['yaw_deg']:.2f} deg" if fresh and s["yaw_deg"] is not None else "Yaw: NO FRESH DATA")
    print(sensor_label("Center ultrasonic", s["center_cm"], tele_age, fresh))
    print(f"Camera           : {'LIVE' if s['camera_ok'] and cam_age < 1.0 else 'NO FRAMES'}")
    print("=======================================\n", flush=True)


# ------------------------- CAMERA + MULTI-TAG DETECTION -------------------------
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
            print(
                f"CAMERA: opened {CAMERA_INDEX} at {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}",
                flush=True,
            )

        ok, frame = cap.read()
        if not ok or frame is None:
            with state_lock:
                state["camera_ok"] = False
            time.sleep(0.1)
            continue

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detector.detectMarkers(gray)
        now = time.monotonic()

        with state_lock:
            mode_now = state["mode"]
            desired_id = state["active_target_tag_id"]
            if mode_now == "TAG_FOLLOW":
                desired_id = TARGET_TAG_ID
            yaw_now = state["yaw_deg"]

        detections = {}
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            for c, marker_id in zip(corners, ids.flatten()):
                tid = int(marker_id)
                pts = c.reshape(4, 2)
                cx = float(pts[:, 0].mean())
                side = sum(math.dist(pts[i], pts[(i + 1) % 4]) for i in range(4)) / 4.0
                if side < 5:
                    continue
                bearing = math.degrees(math.atan((cx - FRAME_W / 2.0) / FX))
                distance = TAG_SIZE_CM * FX / side
                target_yaw = wrap_angle_180(yaw_now - bearing) if yaw_now is not None else None
                detections[tid] = {
                    "id": tid,
                    "bearing": bearing,
                    "distance": distance,
                    "target_yaw": target_yaw,
                    "time": now,
                }

        chosen = None
        if detections:
            if desired_id is not None and desired_id in detections:
                chosen = detections[desired_id]
            elif mode_now == "MANUAL":
                chosen = min(detections.values(), key=lambda d: d["distance"])

        with state_lock:
            for tid, det in detections.items():
                state["visible_tags"][tid] = det
                state["tag_streaks"][tid] = state["tag_streaks"].get(tid, 0) + 1
            for old_tid in list(state["tag_streaks"].keys()):
                if old_tid not in detections:
                    state["tag_streaks"][old_tid] = 0
            if chosen is not None:
                state["tag_id"] = chosen["id"]
                state["tag_bearing"] = chosen["bearing"]
                state["tag_distance"] = chosen["distance"]
                state["tag_target_yaw"] = chosen["target_yaw"]
                state["tag_time"] = chosen["time"]
                if mode_now == "MANUAL" and state["record_phase"] == "IDLE":
                    state["last_known_tag_id"] = chosen["id"]

        if chosen is not None:
            cv2.putText(
                frame,
                f"ID {chosen['id']}  {chosen['bearing']:+.1f} deg  {chosen['distance']:.0f} cm",
                (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 255, 0),
                2,
            )
        elif detections:
            other = min(detections.values(), key=lambda d: d["distance"])
            cv2.putText(
                frame,
                f"SEEN ID {other['id']} (WANT {desired_id}) {other['distance']:.0f} cm",
                (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 200, 255),
                2,
            )
        else:
            cv2.putText(
                frame,
                f"MODE: {mode_now} | NO TAG IN VIEW",
                (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 165, 255) if mode_now != "TAG_FOLLOW" else (0, 0, 255),
                2,
            )

        cv2.putText(
            frame,
            f"Camera {FRAME_W}x{FRAME_H} | Mode {mode_now} | Target {desired_id if desired_id is not None else 'ANY'}",
            (10, FRAME_H - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (255, 255, 255),
            1,
        )
        ok_jpg, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
        if ok_jpg:
            with frame_lock:
                latest_jpeg = encoded.tobytes()
                latest_frame = frame
        with state_lock:
            state["camera_ok"] = True
            state["camera_time"] = now
    if cap is not None:
        cap.release()


# ------------------------- MANUAL DRIVE & API ACTIONS -------------------------
def stop_all_motion():
    with manual_lock:
        manual_ctrl["action"] = "stop"
        manual_ctrl["dir"] = 0
        manual_ctrl["hold_yaw"] = None
    send("x")


def handle_manual_action(action: str, speed: int = 150):
    speed = max(100, min(255, int(speed)))
    with state_lock:
        if state["mode"] in ("DELIVERING", "RECORD_PREP", "RECORD_DOCKING"):
            return False, "Manual controls locked during autonomous navigation"
        if state["mode"] != "MANUAL":
            state["mode"] = "MANUAL"
            state["active_target_tag_id"] = None
        imu_ready = state["imu_ready"]
        yaw_deg = state["yaw_deg"]

    now = time.monotonic()
    with manual_lock:
        prev_action = manual_ctrl["action"]
        manual_ctrl["action"] = action
        manual_ctrl["speed"] = speed
        manual_ctrl["last_time"] = now

        if action == "stop":
            manual_ctrl["dir"] = 0
            manual_ctrl["hold_yaw"] = None
            send("x")
            set_nav_state("MANUAL_IDLE")
            return True, "Stopped"

        if action == "fwd":
            manual_ctrl["dir"] = 1
            if imu_ready and yaw_deg is not None:
                if prev_action != "fwd" or manual_ctrl["hold_yaw"] is None:
                    manual_ctrl["hold_yaw"] = float(yaw_deg)
                hold = manual_ctrl["hold_yaw"]
                send(f"dG400.0,{hold:.2f}")
                set_nav_state("MANUAL_IMU_FWD", hold)
            else:
                manual_ctrl["hold_yaw"] = None
                send(f"c{speed},{speed}")
                set_nav_state("MANUAL_PWM_FWD")
            return True, "Forward"

        manual_ctrl["hold_yaw"] = None
        if action == "rev":
            manual_ctrl["dir"] = -1
            send(f"c-{speed},-{speed}")
            set_nav_state("MANUAL_REV")
        elif action == "arc_l":
            manual_ctrl["dir"] = 1
            inner = max(85, int(speed * 0.50))
            outer = min(230, int(speed * 1.15))
            send(f"c{inner},{outer}")
            set_nav_state("MANUAL_ARC_L")
        elif action == "arc_r":
            manual_ctrl["dir"] = 1
            inner = max(85, int(speed * 0.50))
            outer = min(230, int(speed * 1.15))
            send(f"c{outer},{inner}")
            set_nav_state("MANUAL_ARC_R")
        elif action == "left":
            manual_ctrl["dir"] = 0
            tp = max(220, min(255, speed + 70))
            send(f"c-{tp},{tp}")
            set_nav_state("MANUAL_SPOT_L")
        elif action == "right":
            manual_ctrl["dir"] = 0
            tp = max(220, min(255, speed + 70))
            send(f"c{tp},-{tp}")
            set_nav_state("MANUAL_SPOT_R")
        elif action == "nudge_l":
            manual_ctrl["dir"] = 0
            manual_ctrl["action"] = "stop"
            set_nav_state("MANUAL_NUDGE_L")
            threading.Thread(
                target=lambda: do_turn("L", 15.0, max_deg=20.0, abort_if_tag_lost=False),
                daemon=True,
            ).start()
        elif action == "nudge_r":
            manual_ctrl["dir"] = 0
            manual_ctrl["action"] = "stop"
            set_nav_state("MANUAL_NUDGE_R")
            threading.Thread(
                target=lambda: do_turn("R", 15.0, max_deg=20.0, abort_if_tag_lost=False),
                daemon=True,
            ).start()
        else:
            return False, f"Unknown manual action: {action}"
    return True, action


# ------------------------- HTTP DASHBOARD + API -------------------------
DASHBOARD_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>ROVER IIIT-B — Hospital Delivery &amp; Mapping</title>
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
      padding: 14px;
      font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
      background: var(--bg);
      color: var(--text);
    }
    header {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 12px;
      flex-wrap: wrap;
      gap: 8px;
    }
    h1 { margin: 0; font-size: 1.15rem; }
    .pill {
      padding: 4px 10px;
      border-radius: 999px;
      font-size: 0.78rem;
      font-weight: 600;
      background: var(--card);
      border: 1px solid var(--border);
    }
    .ok { color: #3fb950; border-color: var(--ok); }
    .warn { color: #e3b341; border-color: var(--warn); }
    .bad { color: #ff7b72; border-color: var(--bad); }
    .layout {
      display: grid;
      grid-template-columns: minmax(300px, 560px) 1fr;
      gap: 14px;
      align-items: start;
    }
    @media (max-width: 980px) {
      .layout { grid-template-columns: 1fr; }
    }
    .col { display: flex; flex-direction: column; gap: 12px; }
    .grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(230px, 1fr));
      gap: 12px;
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
    h2 {
      margin: 0 0 8px 0;
      font-size: 0.85rem;
      text-transform: uppercase;
      letter-spacing: 0.04em;
      color: var(--accent);
    }
    table { width: 100%; border-collapse: collapse; font-size: 0.84rem; }
    td { padding: 3px 0; border-bottom: 1px solid #21262d; }
    td:first-child { color: var(--muted); }
    td:last-child { text-align: right; font-family: ui-monospace, Consolas, monospace; font-weight: 600; }
    tr:last-child td { border-bottom: none; }
    .btn-row { display: flex; gap: 6px; flex-wrap: wrap; margin-top: 6px; }
    button {
      background: #21262d;
      color: var(--text);
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 7px 10px;
      font-size: 0.82rem;
      font-weight: 600;
      cursor: pointer;
      user-select: none;
    }
    button:hover { background: #30363d; }
    button.primary { background: #1f6feb; border-color: #388bfd; }
    button.primary:hover { background: #388bfd; }
    button.good { background: #238636; border-color: #2ea043; }
    button.good:hover { background: #2ea043; }
    button.danger { background: #da3633; border-color: #f85149; }
    button.danger:hover { background: #f85149; }
    button.warnbtn { background: #9e6a03; border-color: #d29922; }
    .dpad {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 6px;
      margin-top: 8px;
    }
    .dpad button { padding: 10px 6px; }
    input, select {
      background: #0d1117;
      color: var(--text);
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 6px 8px;
      font-size: 0.82rem;
    }
    .field-row { display: flex; gap: 6px; flex-wrap: wrap; align-items: center; margin-top: 6px; }
    .small { font-size: 0.78rem; color: var(--muted); }
    .route-item {
      display: flex;
      justify-content: space-between;
      align-items: center;
      padding: 4px 0;
      border-bottom: 1px solid #21262d;
      font-size: 0.8rem;
    }
    .route-item:last-child { border-bottom: none; }
  </style>
</head>
<body>
  <header>
    <h1>ROVER IIIT-B &mdash; Hospital Medicine Delivery</h1>
    <div style="display:flex; gap:6px; flex-wrap:wrap;">
      <span id="pill-mode" class="pill">MODE: --</span>
      <span id="pill-nav" class="pill">--</span>
      <span id="pill-imu" class="pill">IMU: --</span>
      <span id="pill-relay" class="pill">RELAY: --</span>
      <span id="pill-cam" class="pill">CAM: --</span>
      <span id="pill-lock" class="pill">BOX: --</span>
    </div>
  </header>

  <div class="layout">
    <div class="col">
      <div class="card video-wrap">
        <h2>Camera Feed (/video)</h2>
        <img src="/video" alt="Rover Camera Stream" />
      </div>

      <div class="card">
        <h2>Nurse Dispatch &amp; Medicine Box</h2>
        <div class="field-row">
          <select id="deliver_dest" style="flex:1; min-width:140px;"></select>
          <button class="good" onclick="dispatchDelivery()">Deliver Medicine</button>
          <button onclick="dispatchReturn()">Return Base (0)</button>
        </div>
        <div class="btn-row">
          <button onclick="setLock(true)">Lock Box (kL)</button>
          <button class="warnbtn" onclick="setLock(false)">Unlock Box (kU)</button>
          <button onclick="setMode('MANUAL')">Manual Mode</button>
          <button onclick="setMode('TAG_FOLLOW')">Tag 0 Follow</button>
          <button class="danger" onclick="emergencyStop()">STOP (Space)</button>
        </div>
        <div class="small" style="margin-top:8px;">
          Delivery: <strong id="delivery_status" style="color:var(--text);">IDLE</strong>
          <span id="delivery_step"></span>
        </div>
      </div>

      <div class="card" id="manual_card">
        <h2>Manual Drive (WASD / Q E / Arrows) <span id="manual_lock_note" class="small" style="color:#e3b341;"></span></h2>
        <div class="field-row">
          <span class="small">Speed: <strong id="speed_val">150</strong></span>
          <input type="range" id="drive_speed" min="110" max="220" value="150"
            oninput="document.getElementById('speed_val').textContent=this.value" style="flex:1;" />
        </div>
        <div class="dpad" id="manual_dpad">
          <button class="manual-btn" onmousedown="startHold('arc_l')" onmouseup="stopHold()" onmouseleave="stopHold()"
                  ontouchstart="startHold('arc_l');event.preventDefault()" ontouchend="stopHold()">Q: Curve L</button>
          <button class="primary manual-btn" onmousedown="startHold('fwd')" onmouseup="stopHold()" onmouseleave="stopHold()"
                  ontouchstart="startHold('fwd');event.preventDefault()" ontouchend="stopHold()">W: Fwd (IMU)</button>
          <button class="manual-btn" onmousedown="startHold('arc_r')" onmouseup="stopHold()" onmouseleave="stopHold()"
                  ontouchstart="startHold('arc_r');event.preventDefault()" ontouchend="stopHold()">E: Curve R</button>

          <button class="manual-btn" onmousedown="startHold('left')" onmouseup="stopHold()" onmouseleave="stopHold()"
                  ontouchstart="startHold('left');event.preventDefault()" ontouchend="stopHold()">A: Spin L</button>
          <button class="danger" onclick="emergencyStop()">STOP</button>
          <button class="manual-btn" onmousedown="startHold('right')" onmouseup="stopHold()" onmouseleave="stopHold()"
                  ontouchstart="startHold('right');event.preventDefault()" ontouchend="stopHold()">D: Spin R</button>

          <button class="manual-btn" onclick="sendOnce('nudge_l')">-15&deg; L</button>
          <button class="manual-btn" onmousedown="startHold('rev')" onmouseup="stopHold()" onmouseleave="stopHold()"
                  ontouchstart="startHold('rev');event.preventDefault()" ontouchend="stopHold()">S: Reverse</button>
          <button class="manual-btn" onclick="sendOnce('nudge_r')">+15&deg; R</button>
        </div>
      </div>
    </div>

    <div class="col">
      <div class="card">
        <h2>Map &amp; Record Room Path (Teach-and-Repeat)</h2>
        <div class="small">
          Last / Current Tag: <strong id="rec_cur_tag" style="color:var(--accent);">--</strong> |
          Status: <strong id="rec_status">OFF</strong>
        </div>
        <div class="field-row">
          <input type="number" id="rec_from_tag" placeholder="From Tag ID" style="width:105px;" />
          <label class="small"><input type="checkbox" id="rec_auto_dock" checked onchange="setAutoDock(this.checked)" /> Auto-dock on next tag</label>
          <button id="btn_rec_start" class="primary" onclick="startRec()">Dock &amp; Record</button>
          <button id="btn_rec_cancel" onclick="cancelRec()" style="display:none;">Cancel</button>
        </div>
        <div id="rec_save_box" style="display:none; margin-top:8px; padding-top:8px; border-top:1px solid var(--border);">
          <div class="field-row">
            <input type="number" id="rec_to_tag" placeholder="Dest Tag ID" style="width:105px;" />
            <input type="text" id="rec_name" placeholder="Name (e.g. Room 101)" style="flex:1; min-width:130px;" />
            <label class="small"><input type="checkbox" id="rec_is_room" checked /> Room</label>
            <button class="good" onclick="saveRec()">Save Room &amp; Path</button>
          </div>
          <div class="small" style="margin-top:4px;" id="rec_live_stats">Segments: 0 | Distance: 0.0 cm</div>
        </div>
        <div style="margin-top:10px; max-height:170px; overflow-y:auto;" id="map_list"></div>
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
          <h2>AprilTags Visible</h2>
          <table>
            <tr><td>Target Tag</td><td id="tag_vis">--</td></tr>
            <tr><td>Tag ID</td><td id="tag_id">--</td></tr>
            <tr><td>Bearing</td><td id="tag_bearing">--</td></tr>
            <tr><td>Distance</td><td id="tag_distance">--</td></tr>
            <tr><td>All Visible</td><td id="visible_tags">--</td></tr>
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

    async function postApi(url, body) {
      try {
        const r = await fetch(url, {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(body || {}),
        });
        return await r.json();
      } catch (e) {
        return { ok: false, error: String(e) };
      }
    }

    let holdTimer = null;
    let heldAction = null;
    let manualAllowed = true;

    function sendOnce(action) {
      if (!manualAllowed && action !== "stop") return;
      const speed = Number(document.getElementById("drive_speed").value || 150);
      postApi("/api/manual", { action, speed });
    }

    function startHold(action) {
      if (!manualAllowed) return;
      if (heldAction === action && holdTimer) return;
      stopHold(false);
      heldAction = action;
      sendOnce(action);
      holdTimer = setInterval(() => sendOnce(action), 140);
    }

    function stopHold(sendStop = true) {
      if (holdTimer) {
        clearInterval(holdTimer);
        holdTimer = null;
      }
      if (heldAction !== null && sendStop) {
        postApi("/api/manual", { action: "stop", speed: 150 });
      }
      heldAction = null;
    }

    function emergencyStop() {
      stopHold(false);
      postApi("/api/mode", { mode: "MANUAL" });
      postApi("/api/manual", { action: "stop", speed: 150 });
    }

    function setMode(mode) { postApi("/api/mode", { mode }); }
    function setLock(lock) { postApi("/api/lock", { lock }); }
    function setAutoDock(enabled) { postApi("/api/record/config", { auto_dock_next: enabled }); }

    function dispatchDelivery() {
      const dest = Number(document.getElementById("deliver_dest").value);
      if (Number.isNaN(dest)) return alert("No saved room selected.");
      postApi("/api/deliver", { dest_tag: dest });
    }

    function dispatchReturn() {
      postApi("/api/deliver", { dest_tag: 0 });
    }

    function startRec() {
      const ft = document.getElementById("rec_from_tag").value;
      postApi("/api/record/start", ft === "" ? {} : { from_tag: Number(ft) });
    }
    function cancelRec() { postApi("/api/record/stop", { save: false }); }
    function saveRec() {
      const tt = document.getElementById("rec_to_tag").value;
      const name = document.getElementById("rec_name").value.trim();
      const isRoom = document.getElementById("rec_is_room").checked;
      if (tt === "") return alert("Enter Destination Tag ID (or hold the tag in view).");
      postApi("/api/record/stop", {
        save: true,
        to_tag: Number(tt),
        name: name || `Room ${tt}`,
        is_room: isRoom,
      });
      document.getElementById("rec_name").value = "";
    }
    function deleteNode(tagId) {
      if (confirm(`Delete Tag ${tagId} and its routes?`)) {
        postApi("/api/map/delete_node", { tag_id: tagId });
      }
    }

    const keyMap = {
      w: "fwd", arrowup: "fwd",
      s: "rev", arrowdown: "rev",
      a: "left", arrowleft: "left",
      d: "right", arrowright: "right",
      q: "arc_l", e: "arc_r",
    };
    window.addEventListener("keydown", (ev) => {
      if (["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement.tagName)) return;
      if (ev.code === "Space") { ev.preventDefault(); emergencyStop(); return; }
      const act = keyMap[ev.key.toLowerCase()];
      if (act && !ev.repeat) { ev.preventDefault(); startHold(act); }
    });
    window.addEventListener("keyup", (ev) => {
      const act = keyMap[ev.key.toLowerCase()];
      if (act && heldAction === act) stopHold(true);
    });
    window.addEventListener("blur", () => stopHold(true));

    let lastMapSig = "";
    function renderMap(mapData) {
      const sig = JSON.stringify(mapData);
      if (sig === lastMapSig) return;
      lastMapSig = sig;

      const sel = document.getElementById("deliver_dest");
      const prevVal = sel.value;
      const nodes = mapData.nodes || [];
      const rooms = nodes.filter((n) => n.is_room || n.tag_id !== 0);
      sel.innerHTML = rooms.length
        ? rooms.map((n) => `<option value="${n.tag_id}">${n.name} (Tag ${n.tag_id})</option>`).join("")
        : `<option value="">-- Record a room first --</option>`;
      if (prevVal && [...sel.options].some((o) => o.value === prevVal)) sel.value = prevVal;

      const listEl = document.getElementById("map_list");
      const edges = mapData.edges || [];
      let html = nodes.map((n) =>
        `<div class="route-item"><span><strong>${n.name}</strong> (Tag ${n.tag_id})${n.is_room ? " [Room]" : ""}</span>` +
        (n.tag_id !== 0 ? `<button onclick="deleteNode(${n.tag_id})" style="padding:2px 6px;font-size:0.72rem;">Del</button>` : "") +
        `</div>`
      ).join("");
      html += edges.map((e) =>
        `<div class="route-item" style="color:var(--muted);">` +
        `<span>Tag ${e.from_tag} &rarr; Tag ${e.to_tag} (${e.segments_count} segs, ${e.total_cm} cm${e.auto_reverse ? ", auto-rev" : ""})</span></div>`
      ).join("");
      listEl.innerHTML = html || `<div class="small">No rooms recorded yet.</div>`;
    }

    async function poll() {
      try {
        const r = await fetch("/status", { cache: "no-store" });
        const d = await r.json();

        setPill("pill-mode", `MODE: ${d.mode}`, d.mode === "DELIVERING" ? "warn" : "ok");
        const navCls = ["IMU_TRACKING", "ARRIVED", "MANUAL_IDLE"].includes(d.nav_state)
          ? "ok" : (d.nav_state === "IMU_COASTING" ? "warn" : "bad");
        setPill("pill-nav", `NAV: ${d.nav_state || "--"}`, navCls);
        setPill("pill-imu", `IMU: ${d.imu_ready ? "READY" : "NOT READY"}`, d.imu_ready ? "ok" : "bad");
        setPill("pill-relay", `RELAY: ${d.relay_on ? "ON" : "OFF"}`, d.relay_on ? "ok" : "");
        setPill("pill-cam", `CAM: ${d.camera_ok ? "LIVE" : "DOWN"}`, d.camera_ok ? "ok" : "bad");
        setPill("pill-lock", `BOX: ${d.lock_locked ? "LOCKED" : "UNLOCKED"}`, d.lock_locked ? "ok" : "warn");

        document.getElementById("delivery_status").textContent = d.delivery_status || "IDLE";
        document.getElementById("delivery_step").textContent = d.delivery_step ? ` — ${d.delivery_step}` : "";

        manualAllowed = d.mode === "MANUAL";
        document.querySelectorAll(".manual-btn").forEach((b) => {
          b.disabled = !manualAllowed;
          b.style.opacity = manualAllowed ? "1" : "0.35";
          b.style.cursor = manualAllowed ? "pointer" : "not-allowed";
        });
        document.getElementById("manual_lock_note").textContent = manualAllowed
          ? "" : `— LOCKED (${d.mode})`;
        if (!manualAllowed && heldAction !== null) stopHold(false);

        const curTag = d.tag_fresh ? d.tag_id : d.last_known_tag_id;
        document.getElementById("rec_cur_tag").textContent = curTag !== null && curTag !== undefined ? `Tag ${curTag}` : "--";
        const fromInp = document.getElementById("rec_from_tag");
        const recPhase = d.record_phase || "IDLE";
        const recBusy = recPhase !== "IDLE";
        if (!recBusy && document.activeElement !== fromInp && curTag !== null && curTag !== undefined) {
          fromInp.value = curTag;
        }
        const phaseLabels = {
          IDLE: "OFF",
          PRE_DOCKING: `DOCKING TO START TAG ${d.record_from_tag}...`,
          RECORDING: `RECORDING FROM TAG ${d.recording?.from_tag}`,
          AUTO_DOCKING: `TAG ${d.record_target_tag} SPOTTED — AUTO-DOCKING...`,
          READY_TO_SAVE: `DOCKED AT TAG ${d.record_target_tag} — ENTER NAME & SAVE`,
        };
        document.getElementById("rec_status").textContent = phaseLabels[recPhase] || recPhase;
        document.getElementById("rec_status").style.color = recPhase === "READY_TO_SAVE" ? "#3fb950" : (recBusy ? "#e3b341" : "var(--muted)");
        document.getElementById("btn_rec_start").style.display = recBusy ? "none" : "inline-block";
        document.getElementById("btn_rec_cancel").style.display = recBusy ? "inline-block" : "none";
        document.getElementById("rec_save_box").style.display = ["RECORDING", "AUTO_DOCKING", "READY_TO_SAVE"].includes(recPhase) ? "block" : "none";
        if (recBusy) {
          const segCount = d.pending_save_edge ? d.pending_save_edge.segments.length : (d.recording?.segments_count || 0);
          const totCm = d.pending_save_edge
            ? d.pending_save_edge.segments.reduce((a, s) => a + s.cm, 0).toFixed(1)
            : (d.recording?.total_cm || 0);
          document.getElementById("rec_live_stats").textContent = `Segments: ${segCount} | Total: ${totCm} cm`;
          const toInp = document.getElementById("rec_to_tag");
          if (document.activeElement !== toInp) {
            if (d.record_target_tag !== null && d.record_target_tag !== undefined) {
              toInp.value = d.record_target_tag;
            } else if (d.tag_fresh && d.tag_id !== d.recording?.from_tag) {
              toInp.value = d.tag_id;
            }
          }
        }
        if (d.map) renderMap(d.map);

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
        document.getElementById("visible_tags").textContent =
          (d.visible_tags_list || []).map((t) => `#${t.id}(${t.distance}cm)`).join(", ") || "--";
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
    def _send_json(self, code: int, obj: dict):
        body = json.dumps(obj, default=str).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self):
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        try:
            return json.loads(raw.decode("utf-8"))
        except json.JSONDecodeError:
            return {}

    def do_POST(self):
        data = self._read_json()

        if self.path == "/api/manual":
            ok, msg = handle_manual_action(
                str(data.get("action", "stop")),
                int(data.get("speed", 150)),
            )
            self._send_json(200 if ok else 400, {"ok": ok, "message": msg})
            return

        if self.path == "/api/mode":
            mode = str(data.get("mode", "MANUAL")).upper()
            if mode not in ("MANUAL", "TAG_FOLLOW"):
                self._send_json(400, {"ok": False, "error": "Invalid mode"})
                return
            delivery_abort.set()
            stop_all_motion()
            with state_lock:
                if state["mode"] in ("RECORD_PREP", "RECORD_DOCKING"):
                    recorder.cancel()
                    state["record_phase"] = "IDLE"
                    state["record_target_tag"] = None
                    state["pending_save_edge"] = None
                state["mode"] = mode
                state["active_target_tag_id"] = TARGET_TAG_ID if mode == "TAG_FOLLOW" else None
                state["delivery_status"] = "IDLE"
                state["delivery_step"] = ""
            set_nav_state("MANUAL_IDLE" if mode == "MANUAL" else "WAITING_TAG")
            self._send_json(200, {"ok": True, "mode": mode})
            return

        if self.path == "/api/record/config":
            with state_lock:
                state["auto_dock_next"] = bool(data.get("auto_dock_next", True))
            self._send_json(200, {"ok": True, "auto_dock_next": state["auto_dock_next"]})
            return

        if self.path == "/api/lock":
            lock = bool(data.get("lock", True))
            send("kL" if lock else "kU")
            with state_lock:
                state["lock_locked"] = lock
            self._send_json(200, {"ok": True, "lock_locked": lock})
            return

        if self.path == "/api/record/start":
            s = snapshot()
            from_tag = data.get("from_tag")
            if from_tag is None:
                from_tag = s["tag_id"] if s["tag_time"] and (time.monotonic() - s["tag_time"] < 1.5) else s["last_known_tag_id"]
            if from_tag is None:
                from_tag = 0
            from_tag = int(from_tag)
            delivery_abort.clear()
            stop_all_motion()
            with state_lock:
                state["pending_save_edge"] = None
                state["record_from_tag"] = from_tag
                state["record_target_tag"] = None
                state["active_target_tag_id"] = from_tag
                state["record_phase"] = "PRE_DOCKING"
                state["mode"] = "RECORD_PREP"
            self._send_json(200, {"ok": True, "record_phase": "PRE_DOCKING", "from_tag": from_tag})
            return

        if self.path == "/api/record/stop":
            if not bool(data.get("save", False)):
                delivery_abort.set()
                stop_all_motion()
                recorder.cancel()
                with state_lock:
                    state["record_phase"] = "IDLE"
                    state["record_target_tag"] = None
                    state["pending_save_edge"] = None
                    if state["mode"] in ("RECORD_PREP", "RECORD_DOCKING"):
                        state["mode"] = "MANUAL"
                    state["active_target_tag_id"] = None
                self._send_json(200, {"ok": True, "saved": False})
                return
            s = snapshot()
            to_tag = data.get("to_tag")
            if to_tag is None:
                to_tag = s.get("record_target_tag")
            if to_tag is None:
                self._send_json(400, {"ok": False, "error": "to_tag required"})
                return
            to_tag = int(to_tag)
            name = str(data.get("name", f"Room {to_tag}"))
            is_room = bool(data.get("is_room", True))

            rec = s.get("pending_save_edge")
            if rec is None:
                try:
                    send("e")
                except Exception:
                    pass
                time.sleep(0.08)
                s = snapshot()
                recorder.update(s["left_ticks"], s["right_ticks"], s["yaw_deg"], manual_ctrl["dir"])
                end_yaw = float(s["yaw_deg"]) if s["yaw_deg"] is not None else 0.0
                if s["tag_time"] and (time.monotonic() - s["tag_time"] < 1.0) and s["tag_id"] == to_tag:
                    end_yaw = wrap_angle_180(end_yaw - float(s["tag_bearing"]))
                rec = recorder.finish(end_yaw)
            if rec is None:
                self._send_json(400, {"ok": False, "error": "Recorder was not active"})
                return
            hospital_map.upsert_node(to_tag, name, is_room=is_room, dock_yaw=rec["end_yaw"])
            hospital_map.upsert_edge(
                rec["from_tag"], to_tag, rec["start_yaw"], rec["end_yaw"], rec["segments"], create_reverse=True
            )
            with state_lock:
                state["last_known_tag_id"] = to_tag
                state["record_phase"] = "IDLE"
                state["record_target_tag"] = None
                state["pending_save_edge"] = None
                state["active_target_tag_id"] = None
            self._send_json(200, {"ok": True, "saved": True, "edge": rec})
            return

        if self.path == "/api/map/delete_node":
            hospital_map.delete_node(int(data.get("tag_id")))
            self._send_json(200, {"ok": True})
            return

        if self.path == "/api/map/delete_edge":
            hospital_map.delete_edge(int(data.get("from_tag")), int(data.get("to_tag")))
            self._send_json(200, {"ok": True})
            return

        if self.path == "/api/deliver":
            dest_tag = int(data.get("dest_tag", 0))
            s = snapshot()
            now = time.monotonic()
            start_tag = s["last_known_tag_id"]
            if s["tag_time"] and (now - s["tag_time"] < 1.5) and s["tag_id"] is not None:
                start_tag = int(s["tag_id"])
            if start_tag is None:
                start_tag = 0
            path = hospital_map.find_path(start_tag, dest_tag)
            if path is None:
                self._send_json(
                    400,
                    {"ok": False, "error": f"No recorded route from Tag {start_tag} to Tag {dest_tag}"},
                )
                return
            delivery_abort.clear()
            with state_lock:
                state["delivery_dest_tag"] = dest_tag
                state["delivery_path"] = path
                state["delivery_status"] = "STARTING"
                state["delivery_step"] = f"Tag {start_tag} -> Tag {dest_tag}"
                state["mode"] = "DELIVERING"
            self._send_json(200, {"ok": True, "start_tag": start_tag, "dest_tag": dest_tag, "legs": len(path)})
            return

        self.send_error(404)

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
            self._send_json(200, status_payload())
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
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(data)).encode()
                        + b"\r\n\r\n"
                        + data
                        + b"\r\n"
                    )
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
        if camera_stop.is_set() or delivery_abort.is_set():
            send("x")
            return None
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


def set_nav_state(nav_state, target_yaw=None, target_dist=None):
    with state_lock:
        prev = state["nav_state"]
        state["nav_state"] = nav_state
        state["nav_target_yaw"] = target_yaw
        state["nav_target_distance"] = target_dist
    if prev != nav_state:
        print(f"NAV STATE: {nav_state}", flush=True)


def run_tag_homing_step(s, now, was_tracking, locked_target_yaw, locked_distance):
    """Run one iteration of IMU-guided AprilTag homing. Returns (was_tracking, locked_target_yaw, locked_distance, arrived)."""
    tag_age = (now - s["tag_time"]) if s["tag_time"] else 999.0
    tag_fresh = tag_age < TAG_FRESH_S
    coast_limit = TAG_CLOSE_COAST_S if (locked_distance is not None and locked_distance < 70.0) else TAG_COAST_S
    tag_coasting = (not tag_fresh) and was_tracking and (tag_age < coast_limit)

    if not tag_fresh and not tag_coasting:
        set_nav_state("WAITING_TAG")
        if s["motion_state"] != 0:
            send("x")
        return False, None, None, False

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
            set_nav_state("ARRIVED", locked_target_yaw, distance)
            return False, locked_target_yaw, distance, True
    else:
        bearing = float(s["tag_bearing"]) if s["tag_bearing"] is not None else 0.0
        distance = locked_distance if locked_distance is not None else 100.0

    telemetry_fresh = s["telemetry_time"] and (now - s["telemetry_time"] < 0.8)
    center_cm = s["center_cm"]
    if telemetry_fresh and center_cm is not None and center_cm <= OBSTACLE_STOP_CM:
        send("x")
        set_nav_state("OBSTACLE_TURN", locked_target_yaw, distance)
        left_cm = s["left_cm"] if s["left_cm"] is not None else 0
        right_cm = s["right_cm"] if s["right_cm"] is not None else 0
        avoid_dir = "L" if left_cm >= right_cm else "R"
        send("c-185,-185")
        time.sleep(0.25)
        send("x")
        do_turn(avoid_dir, OBSTACLE_TURN_DEG, max_deg=MAX_HARD_TURN_DEG, abort_if_tag_lost=False)
        return False, locked_target_yaw, locked_distance, False

    if tag_fresh and abs(bearing) >= SHARP_TURN_DEG:
        send("x")
        set_nav_state("SHARP_TURN", locked_target_yaw, distance)
        direction = "R" if bearing > 0 else "L"
        do_turn(direction, abs(bearing), max_deg=MAX_HARD_TURN_DEG, abort_if_tag_lost=True)
        return False, locked_target_yaw, locked_distance, False

    if s["imu_ready"] and locked_target_yaw is not None:
        set_nav_state("IMU_TRACKING" if tag_fresh else "IMU_COASTING", locked_target_yaw, distance)
        if tag_fresh or s["motion_state"] != 2:
            rem_cm = max(10.5, min(MAX_DRIVE_STEP_CM, (distance - STOP_DISTANCE_CM) + 10.0))
            send(f"dG{rem_cm:.1f},{locked_target_yaw:.2f}")
        return was_tracking, locked_target_yaw, locked_distance, False

    if tag_fresh:
        set_nav_state("PWM_TRACKING", None, distance)
        base_pwm = BASE_DRIVE_PWM if distance > 70.0 else MIN_DRIVE_PWM
        steer = max(-MAX_STEER_PWM, min(MAX_STEER_PWM, int(round(STEER_KP * bearing))))
        left_pwm = max(0, min(220, base_pwm + steer))
        right_pwm = max(0, min(220, base_pwm - steer))
        send(f"c{left_pwm},{right_pwm}")
    else:
        send("x")
    return was_tracking, locked_target_yaw, locked_distance, False


def _encoder_dist_cm(l_now, r_now, l_base, r_base):
    if None in (l_now, r_now, l_base, r_base):
        return 0.0
    dl = max(0, l_now - l_base)
    dr = max(0, r_now - r_base)
    return ((dl + dr) * 0.5) * CM_PER_TICK


def dock_at_tag(target_tag_id: int, record_dir: bool = False, timeout_s: float = 25.0) -> bool:
    """Autonomously home onto target_tag_id and stop centered at STOP_DISTANCE_CM."""
    with state_lock:
        state["active_target_tag_id"] = int(target_tag_id)
    was_t, lock_yaw, lock_dist = False, None, None
    align_retries = 0
    deadline = time.monotonic() + timeout_s

    while time.monotonic() < deadline and not delivery_abort.is_set() and not camera_stop.is_set():
        s = snapshot()
        now = time.monotonic()
        vis = s.get("visible_tags", {}).get(int(target_tag_id))
        if vis and (now - vis["time"] < TAG_FRESH_S):
            if vis["distance"] <= STOP_DISTANCE_CM:
                if abs(vis["bearing"]) <= ALIGN_TOLERANCE_DEG or align_retries >= 2:
                    send("x")
                    if record_dir:
                        manual_ctrl["dir"] = 0
                    set_nav_state("ARRIVED", lock_yaw, vis["distance"])
                    return True
                # Slightly crooked at 45cm: back up briefly so IMU-guided pull-in centers it
                align_retries += 1
                if record_dir:
                    manual_ctrl["dir"] = -1
                send("c-165,-165")
                time.sleep(0.28)
                send("x")
                time.sleep(0.10)
                continue

            if record_dir:
                manual_ctrl["dir"] = 1
            # Ensure run_tag_homing_step sees this tag's detection
            s["tag_id"] = vis["id"]
            s["tag_bearing"] = vis["bearing"]
            s["tag_distance"] = vis["distance"]
            s["tag_target_yaw"] = vis["target_yaw"]
            s["tag_time"] = vis["time"]

        was_t, lock_yaw, lock_dist, arrived = run_tag_homing_step(s, now, was_t, lock_yaw, lock_dist)
        if arrived:
            if record_dir:
                manual_ctrl["dir"] = 0
            return True
        time.sleep(0.10)

    send("x")
    if record_dir:
        manual_ctrl["dir"] = 0
    return False


def execute_delivery():
    s = snapshot()
    path = list(s["delivery_path"])
    dest_tag = s["delivery_dest_tag"]
    dest_node = hospital_map.nodes.get(str(dest_tag), {})
    dest_name = dest_node.get("name", f"Tag {dest_tag}")

    # Step 0: Canonical pre-docking at starting tag so initial position/angle never breaks playback
    if path:
        start_tag = path[0]["from_tag"]
        vis_start = s.get("visible_tags", {}).get(start_tag)
        if vis_start and (time.monotonic() - vis_start["time"] < 1.5):
            with state_lock:
                state["delivery_status"] = f"PRE_DOCKING_TAG_{start_tag}"
                state["delivery_step"] = f"Aligning at Tag {start_tag} before departure"
            dock_at_tag(start_tag, record_dir=False, timeout_s=20.0)
            time.sleep(0.15)

    yaw_offset = None
    total_legs = len(path)

    for leg_idx, edge in enumerate(path):
        if delivery_abort.is_set() or camera_stop.is_set():
            send("x")
            return

        from_tag = edge["from_tag"]
        to_tag = edge["to_tag"]
        segments = edge.get("segments", [])
        to_name = hospital_map.nodes.get(str(to_tag), {}).get("name", f"Tag {to_tag}")

        with state_lock:
            state["active_target_tag_id"] = to_tag
            state["delivery_status"] = "NAVIGATING_PATH"
            state["delivery_step"] = f"Leg {leg_idx + 1}/{total_legs}: Tag {from_tag} -> {to_name}"

        s = snapshot()
        now = time.monotonic()
        cur_yaw = float(s["yaw_deg"]) if s["yaw_deg"] is not None else 0.0
        vis_from = s.get("visible_tags", {}).get(from_tag)
        expected_dock_yaw = float(edge.get("dock_facing_yaw", edge["start_yaw"]))
        if yaw_offset is None:
            if vis_from and (now - vis_from["time"] < 1.2):
                facing = wrap_angle_180(cur_yaw - vis_from["bearing"])
                yaw_offset = wrap_angle_180(expected_dock_yaw - facing)
            else:
                yaw_offset = wrap_angle_180(expected_dock_yaw - cur_yaw)

        early_tag_spotted = False
        for seg_idx, seg in enumerate(segments):
            if delivery_abort.is_set() or camera_stop.is_set():
                send("x")
                return

            seg_cm = float(seg.get("cm", 0.0))
            if seg_cm < 1.0:
                continue
            seg_dir = int(seg.get("dir", 1))
            target_yaw = wrap_angle_180(float(seg["yaw"]) - yaw_offset)
            is_last_seg = seg_idx == len(segments) - 1

            s = snapshot()
            cur_yaw = float(s["yaw_deg"]) if s["yaw_deg"] is not None else target_yaw
            yaw_diff = wrap_angle_180(target_yaw - cur_yaw)

            # Large corner/reversal between segments: pivot first
            if abs(yaw_diff) >= 35.0:
                send("x")
                set_nav_state("PATH_PIVOT", target_yaw)
                turn_dir = "L" if yaw_diff > 0 else "R"
                do_turn(turn_dir, abs(yaw_diff), max_deg=180.0, abort_if_tag_lost=False)

            send("e")
            time.sleep(0.06)
            s = snapshot()
            base_l, base_r = s["left_ticks"], s["right_ticks"]
            traveled = 0.0
            last_tick_time = time.monotonic()

            while traveled < seg_cm:
                if delivery_abort.is_set() or camera_stop.is_set():
                    send("x")
                    return

                s = snapshot()
                now = time.monotonic()

                # Switch early to visual homing near the end of the leg once to_tag is visible
                if seg_idx >= max(0, len(segments) - 2):
                    vis_to = s.get("visible_tags", {}).get(to_tag)
                    if vis_to and (now - vis_to["time"] < TAG_FRESH_S):
                        early_tag_spotted = True
                        break

                tele_fresh = s["telemetry_time"] and (now - s["telemetry_time"] < 0.8)
                if tele_fresh and s["center_cm"] is not None and s["center_cm"] <= OBSTACLE_STOP_CM and seg_dir >= 0:
                    send("x")
                    set_nav_state("WAITING_OBSTACLE", target_yaw)
                    with state_lock:
                        state["delivery_status"] = "OBSTACLE_WAIT"
                    time.sleep(0.25)
                    continue

                with state_lock:
                    state["delivery_status"] = "NAVIGATING_PATH"
                set_nav_state(f"PATH_SEG_{seg_idx + 1}", target_yaw, round(seg_cm - traveled, 1))

                new_dist = _encoder_dist_cm(s["left_ticks"], s["right_ticks"], base_l, base_r)
                if new_dist > traveled + 0.1:
                    last_tick_time = now
                traveled = new_dist

                # Fallback guard if encoder ticks are missing
                if now - last_tick_time > 4.0 and s["motion_state"] == 0:
                    break

                rem_seg = max(2.0, seg_cm - traveled)
                if seg_dir >= 0:
                    lead = 10.0 if is_last_seg else 15.0
                    rem_cmd = max(10.5, min(MAX_DRIVE_STEP_CM, rem_seg + lead))
                    send(f"dG{rem_cmd:.1f},{target_yaw:.2f}")
                else:
                    send("c-145,-145")

                time.sleep(0.10)

            if early_tag_spotted:
                break

        # Final visual homing onto to_tag (even if it wasn't visible earlier on the route)
        with state_lock:
            state["delivery_status"] = f"HOMING_TAG_{to_tag}"
            state["delivery_step"] = f"Leg {leg_idx + 1}/{total_legs}: Docking at {to_name}"

        # Wait briefly or sweep gently to acquire to_tag if just out of frame
        acquired = early_tag_spotted
        acquire_deadline = time.monotonic() + 2.0
        sweep_step = 0
        while not acquired and not delivery_abort.is_set() and not camera_stop.is_set():
            s = snapshot()
            now = time.monotonic()
            vis_to = s.get("visible_tags", {}).get(to_tag)
            if vis_to and (now - vis_to["time"] < TAG_FRESH_S):
                acquired = True
                break
            if now > acquire_deadline:
                if sweep_step == 0:
                    do_turn("L", 22.0, max_deg=30.0, abort_if_tag_lost=False)
                elif sweep_step == 1:
                    do_turn("R", 44.0, max_deg=50.0, abort_if_tag_lost=False)
                else:
                    break
                sweep_step += 1
                acquire_deadline = time.monotonic() + 1.2
            time.sleep(0.1)

        if not acquired:
            send("x")
            with state_lock:
                state["delivery_status"] = f"TAG_{to_tag}_NOT_FOUND"
                state["mode"] = "MANUAL"
                state["active_target_tag_id"] = None
            set_nav_state("MANUAL_IDLE")
            return

        # Home until centered within STOP_DISTANCE_CM
        dock_at_tag(to_tag, record_dir=False, timeout_s=25.0)
        with state_lock:
            state["last_known_tag_id"] = to_tag

    # Completed all legs
    send("x")
    if dest_node.get("is_room", False) and dest_tag != 0:
        send("kU")
        with state_lock:
            state["lock_locked"] = False
    with state_lock:
        state["delivery_status"] = f"ARRIVED: {dest_name}"
        state["delivery_step"] = "Ready for medicine pickup" if dest_tag != 0 else "Back at Pharmacy Base"
        state["mode"] = "MANUAL"
        state["active_target_tag_id"] = None
    set_nav_state("ARRIVED")


def navigation_worker():
    print("NAV: ready (starting in MANUAL mode; use web UI to drive, record, or deliver)", flush=True)
    last_stop_sent = 0.0
    was_tracking = False
    locked_target_yaw = None
    locked_distance = None

    while not camera_stop.is_set():
        s = snapshot()
        now = time.monotonic()
        mode = s["mode"]

        if mode == "DELIVERING":
            execute_delivery()
            was_tracking = False
            locked_target_yaw = None
            locked_distance = None
            time.sleep(0.1)
            continue

        if mode == "RECORD_PREP":
            from_tag = s["record_from_tag"] if s["record_from_tag"] is not None else 0
            vis_from = s.get("visible_tags", {}).get(from_tag)
            if vis_from and (now - vis_from["time"] < 1.5):
                dock_at_tag(from_tag, record_dir=False, timeout_s=20.0)
            if delivery_abort.is_set() or snapshot()["mode"] != "RECORD_PREP":
                time.sleep(0.1)
                continue
            try:
                send("e")
            except Exception:
                pass
            time.sleep(0.08)
            s2 = snapshot()
            start_yaw = float(s2["yaw_deg"]) if s2["yaw_deg"] is not None else 0.0
            vis_from = s2.get("visible_tags", {}).get(from_tag)
            if vis_from and (time.monotonic() - vis_from["time"] < 1.0):
                start_yaw = wrap_angle_180(start_yaw - float(vis_from["bearing"]))
            recorder.start(from_tag, start_yaw, s2["left_ticks"], s2["right_ticks"])
            if str(from_tag) not in hospital_map.nodes:
                hospital_map.upsert_node(from_tag, f"Tag {from_tag}", is_room=(from_tag != 0), dock_yaw=start_yaw)
            with state_lock:
                state["record_phase"] = "RECORDING"
                state["record_started_at"] = time.monotonic()
                state["active_target_tag_id"] = None
                state["mode"] = "MANUAL"
            set_nav_state("MANUAL_IDLE")
            time.sleep(0.08)
            continue

        if mode == "RECORD_DOCKING":
            target_tid = s["record_target_tag"]
            if target_tid is not None:
                dock_at_tag(int(target_tid), record_dir=True, timeout_s=25.0)
            if delivery_abort.is_set() or snapshot()["mode"] != "RECORD_DOCKING":
                time.sleep(0.1)
                continue
            try:
                send("e")
            except Exception:
                pass
            time.sleep(0.08)
            s2 = snapshot()
            recorder.update(s2["left_ticks"], s2["right_ticks"], s2["yaw_deg"], 1)
            end_yaw = float(s2["yaw_deg"]) if s2["yaw_deg"] is not None else 0.0
            vis_to = s2.get("visible_tags", {}).get(target_tid)
            if vis_to and (time.monotonic() - vis_to["time"] < 1.0):
                end_yaw = wrap_angle_180(end_yaw - float(vis_to["bearing"]))
            finished = recorder.finish(end_yaw)
            with state_lock:
                state["pending_save_edge"] = finished
                state["record_phase"] = "READY_TO_SAVE"
                state["active_target_tag_id"] = None
                state["mode"] = "MANUAL"
            set_nav_state("ARRIVED")
            time.sleep(0.1)
            continue

        if mode == "MANUAL":
            was_tracking = False
            locked_target_yaw = None
            locked_distance = None
            with manual_lock:
                act = manual_ctrl["action"]
                last_t = manual_ctrl["last_time"]
                if act != "stop" and (now - last_t > MANUAL_HEARTBEAT_TIMEOUT_S):
                    manual_ctrl["action"] = "stop"
                    manual_ctrl["dir"] = 0
                    manual_ctrl["hold_yaw"] = None
                    send("x")
                    set_nav_state("MANUAL_IDLE")

            # Auto-dock when a new tag enters frame during Record Mode
            if (
                s["record_phase"] == "RECORDING"
                and s["auto_dock_next"]
                and recorder.active
                and (recorder.total_cm >= AUTO_DOCK_MIN_TRAVEL_CM or (now - s["record_started_at"]) >= 1.5)
            ):
                for tid, vis in s.get("visible_tags", {}).items():
                    if tid == recorder.from_tag:
                        continue
                    if (now - vis["time"] < TAG_FRESH_S) and vis["distance"] <= 280.0 and s["tag_streaks"].get(tid, 0) >= 2:
                        stop_all_motion()
                        with state_lock:
                            state["record_target_tag"] = tid
                            state["active_target_tag_id"] = tid
                            state["record_phase"] = "AUTO_DOCKING"
                            state["mode"] = "RECORD_DOCKING"
                        print(f"RECORDER: spotted Tag {tid} ({vis['distance']:.0f} cm); locking manual & auto-docking", flush=True)
                        break

            time.sleep(0.08)
            continue

        # TAG_FOLLOW mode (classic continuous Tag 0 tracking)
        tag_age = (now - s["tag_time"]) if s["tag_time"] else 999.0
        if tag_age >= TAG_FRESH_S and not was_tracking:
            set_nav_state("WAITING_TAG")
            if now - last_stop_sent > 0.5:
                send("x")
                last_stop_sent = now
            time.sleep(0.08)
            continue

        was_tracking, locked_target_yaw, locked_distance, arrived = run_tag_homing_step(
            s, now, was_tracking, locked_target_yaw, locked_distance
        )
        time.sleep(0.4 if arrived else 0.10)


def monitor_worker():
    last_print = 0.0
    last_encoder_poll = 0.0
    while not camera_stop.is_set():
        now = time.monotonic()
        with state_lock:
            fast_poll = recorder.active or state["mode"] in ("DELIVERING", "RECORD_PREP", "RECORD_DOCKING")
        poll_interval = 0.2 if fast_poll else 1.0
        if now - last_encoder_poll >= poll_interval:
            try:
                send("e")
            except Exception:
                pass
            last_encoder_poll = now
        if CONSOLE_DIAGNOSTICS and now - last_print >= STATUS_PRINT_INTERVAL_S:
            print_diagnostics()
            last_print = now
        time.sleep(0.08)


def start_app_once():
    global app_started
    if app_started:
        return
    app_started = True
    print("ROVER APP: starting Hospital Delivery + AprilTag Navigation", flush=True)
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
