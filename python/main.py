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
import socket
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

import cv2
from arduino.app_utils import App, Bridge

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from navigator import (
    CM_PER_TICK,
    HospitalMap,
    PathRecorder,
    simplify_segments,
    wrap_angle_180,
)
from pharmacy import (
    ESP32BoxClient,
    MedicineCatalog,
    NURSE_HTML,
    NurseRegistry,
    OrderManager,
)

# ------------------------- CONFIG -------------------------
CAMERA_INDEX = "/dev/video0"
FRAME_W, FRAME_H = 640, 480
CAMERA_HFOV_DEG = 65.0
TAG_SIZE_CM = 15.0
TARGET_TAG_ID = 0
STOP_DISTANCE_CM = 70.0
ALIGN_TOLERANCE_DEG = 4.0
DOCK_DIST_TOL_CM = 5.0
AUTO_DOCK_MIN_TRAVEL_CM = 15.0
MAX_DRIVE_STEP_CM = 60.0
MAX_HARD_TURN_DEG = 45.0
SHARP_TURN_DEG = 20.0
BASE_DRIVE_PWM = 150
MIN_DRIVE_PWM = 150
MANUAL_FWD_PWM = 150
MANUAL_TURN_PWM = 255
STEER_KP = 4.5
MAX_STEER_PWM = 105
OBSTACLE_STOP_CM = 35.0
OBSTACLE_TURN_DEG = 30.0
TAG_LOST_STOP_S = 1.0
TAG_FRESH_S = 0.65
TAG_COAST_S = 1.8
TAG_CLOSE_COAST_S = 0.6
MANUAL_HEARTBEAT_TIMEOUT_S = 0.55
CAMERA_PORT = 8080
STATUS_PRINT_INTERVAL_S = 2.0
CONSOLE_DIAGNOSTICS = False

# Firmware stop lead (must match DRIVE_STOP_LEAD_CM in the sketch)
DRIVE_LEAD_CM = 5.0
CHAIN_LEAD_CM = 30.0

# Replay (teach-and-repeat)
PIVOT_THRESHOLD_DEG = 10.0
MAX_TURN_CHUNK_DEG = 80.0
REPLAY_OBSTACLE_STOP_CM = 30.0
OBSTACLE_WAIT_TIMEOUT_S = 12.0
SEG_NO_PROGRESS_S = 5.0
EARLY_TAG_MAX_CM = 400.0
FINAL_DONE_TOL_CM = 5.0

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
MAP_PATH = os.path.join(BASE_DIR, "hospital_map.json")
NURSES_PATH = os.path.join(BASE_DIR, "nurses.json")
INVENTORY_PATH = os.path.join(BASE_DIR, "inventory.json")
BOX_CONFIG_PATH = os.path.join(BASE_DIR, "box_config.json")

# ------------------------- SHARED STATE -------------------------
state_lock = threading.RLock()
bridge_lock = threading.Lock()
manual_lock = threading.Lock()
command_events = queue.Queue()

hospital_map = HospitalMap(MAP_PATH)
recorder = PathRecorder()
esp32_box = ESP32BoxClient(BOX_CONFIG_PATH)
nurse_registry = NurseRegistry(NURSES_PATH)
med_catalog = MedicineCatalog(INVENTORY_PATH)
order_mgr = OrderManager()

delivery_abort = threading.Event()

state = {
    "mode": "MANUAL",  # MANUAL | TAG_FOLLOW | DELIVERING | RECORD_PREP | RECORD_DOCKING
    "mcu_seen": False,
    "imu_ready": False,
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
    "ticks_time": 0.0,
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
    "docked_tag0": False,
    "tag0_dock_yaw": None,
    "record_phase": "IDLE",  # IDLE | DOCKING_0 | RECORDING | AUTO_DOCKING | READY_TO_SAVE
    "record_from_tag": None,
    "record_target_tag": None,
    "record_started_at": 0.0,
    "record_note": "",
    "pending_save_edge": None,
    "delivery_dest_tag": None,
    "delivery_status": "IDLE",
    "delivery_path": [],
    "delivery_step": "",
    "delivery_arrived_seq": 0,
    "delivery_arrived_msg": "",
    "last_event": "",
}

manual_ctrl = {
    "action": "stop",
    "speed": 150,
    "throttle": 0.0,
    "steer": 0.0,
    "last_pwm": (0, 0),
    "dir": 0,  # +1 fwd/arc, -1 rev, 0 spot turn/idle
    "hold_yaw": None,
    "last_time": 0.0,
    "last_cmd_sent": 0.0,
}

frame_lock = threading.Lock()
frame_cond = threading.Condition(frame_lock)
frame_seq = 0
latest_jpeg = None
latest_frame = None
last_nurse_ping = 0.0
camera_stop = threading.Event()
app_start_lock = threading.Lock()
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
                if len(parts) >= 10:
                    state["left_ticks"] = int(parts[8])
                    state["right_ticks"] = int(parts[9])
                    state["ticks_time"] = now
                state["telemetry_time"] = now
            elif parts[0].startswith("e"):
                if parts[0] == "e" and len(parts) >= 3:
                    state["left_ticks"] = int(parts[1])
                    state["right_ticks"] = int(parts[2])
                    state["ticks_time"] = now
                elif len(parts[0]) > 1 and len(parts) >= 2:
                    state["left_ticks"] = int(parts[0][1:])
                    state["right_ticks"] = int(parts[1])
                    state["ticks_time"] = now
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
    except (ValueError, IndexError, TypeError):
        pass

    if not line.startswith("o,"):
        print("MCU:", line, flush=True)
    if line.startswith(("t", "d", "z", "k", "ERROR")):
        if command_events.qsize() < 200:
            command_events.put(line)


Bridge.provide("evt", on_evt)


def send(cmd: str):
    with bridge_lock:
        try:
            Bridge.call("cmd", cmd)
        except Exception as exc:
            print(f"BRIDGE ERROR ({cmd}): {exc}", flush=True)


_last_dg_time = 0.0
_last_dg_yaw = None


def send_guided_drive(rem_cm: float, target_yaw: float, motion_state, force: bool = False):
    """Rate-limit dG updates so we never flood Arduino_RouterBridge."""
    global _last_dg_time, _last_dg_yaw
    now = time.monotonic()
    yaw_changed = _last_dg_yaw is None or abs(wrap_angle_180(target_yaw - _last_dg_yaw)) >= 2.0
    if force or motion_state != 2 or yaw_changed or (now - _last_dg_time) >= 0.25:
        send(f"dG{rem_cm:.1f},{target_yaw:.2f}")
        _last_dg_time = now
        _last_dg_yaw = target_yaw


def clear_command_events():
    while True:
        try:
            command_events.get_nowait()
        except queue.Empty:
            return


def snapshot():
    """Copy of state. Nested dicts are copied too so other threads can't change them mid-iteration."""
    with state_lock:
        d = dict(state)
        d["visible_tags"] = dict(state["visible_tags"])
        d["tag_streaks"] = dict(state["tag_streaks"])
        return d


def aborted():
    return delivery_abort.is_set() or camera_stop.is_set()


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
    esp_snap = esp32_box.snapshot()
    if esp_snap["online"]:
        s["lock_locked"] = bool(esp_snap.get("locked", True))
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
            "esp32": esp_snap,
            "active_order": order_mgr.public_active(),
            "order_history": order_mgr.public_history()[:5],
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
params.adaptiveThreshWinSizeMin = 7
params.adaptiveThreshWinSizeMax = 21
params.adaptiveThreshWinSizeStep = 14
params.minMarkerPerimeterRate = 0.04
detector = cv2.aruco.ArucoDetector(dictionary, params)


def _try_open_camera():
    candidates = []
    for item in (CAMERA_INDEX, 0, "/dev/video0", 2, "/dev/video2", 1, "/dev/video1"):
        if item not in candidates:
            candidates.append(item)
    for cand in candidates:
        attempts = [(cand, cv2.CAP_V4L2), (cand, cv2.CAP_ANY)]
        if isinstance(cand, str) and cand.startswith("/dev/video"):
            suffix = cand[len("/dev/video"):]
            if suffix.isdigit():
                attempts.insert(1, (int(suffix), cv2.CAP_V4L2))
        for src, api in attempts:
            cap = cv2.VideoCapture(src, api)
            if cap is None or not cap.isOpened():
                if cap is not None:
                    cap.release()
                continue
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            ok, frame = cap.read()
            if ok and frame is not None:
                return cap, src
            cap.release()
    return None, None


def camera_worker():
    global latest_jpeg, latest_frame, frame_seq
    cap = None
    fail_reads = 0
    frame_idx = 0
    last_chosen = None
    last_other = None
    while not camera_stop.is_set():
        if cap is None or not cap.isOpened():
            if cap is not None:
                cap.release()
                cap = None
            cap, opened_src = _try_open_camera()
            if cap is None:
                with state_lock:
                    state["camera_ok"] = False
                print(f"CAMERA: cannot open {CAMERA_INDEX} or fallback video devices; retrying", flush=True)
                time.sleep(2)
                continue
            fail_reads = 0
            print(
                f"CAMERA: opened {opened_src} at {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}",
                flush=True,
            )

        ok, frame = cap.read()
        if not ok or frame is None:
            fail_reads += 1
            with state_lock:
                state["camera_ok"] = False
            if fail_reads >= 5:
                print("CAMERA: frame capture lost; reopening camera", flush=True)
                cap.release()
                cap = None
                fail_reads = 0
            time.sleep(0.1)
            continue
        fail_reads = 0
        frame_idx += 1
        now = time.monotonic()

        with state_lock:
            mode_now = state["mode"]
            rec_phase_now = state["record_phase"]
            desired_id = state["active_target_tag_id"]
            if mode_now == "TAG_FOLLOW":
                desired_id = TARGET_TAG_ID
            yaw_now = state["yaw_deg"]

        run_detect = (mode_now != "MANUAL") or (rec_phase_now == "RECORDING") or (frame_idx % 2 == 0)
        detections = {}
        chosen = None
        other = None
        if run_detect:
            try:
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                corners, ids, _ = detector.detectMarkers(gray)
            except cv2.error:
                time.sleep(0.05)
                continue
            now = time.monotonic()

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
                        "side_px": side,
                        "target_yaw": target_yaw,
                        "time": now,
                    }

            if detections:
                if desired_id is not None and desired_id in detections:
                    chosen = detections[desired_id]
                elif mode_now == "MANUAL":
                    chosen = min(detections.values(), key=lambda d: d["distance"])
                else:
                    other = min(detections.values(), key=lambda d: d["distance"])

            with state_lock:
                for tid, det in detections.items():
                    state["visible_tags"][tid] = det
                    state["tag_streaks"][tid] = state["tag_streaks"].get(tid, 0) + 1
                for old_tid in list(state["tag_streaks"].keys()):
                    if old_tid not in detections:
                        prev_vis = state["visible_tags"].get(old_tid)
                        if not prev_vis or (now - prev_vis["time"]) > 0.8:
                            state["tag_streaks"][old_tid] = 0
                if chosen is not None:
                    state["tag_id"] = chosen["id"]
                    state["tag_bearing"] = chosen["bearing"]
                    state["tag_distance"] = chosen["distance"]
                    state["tag_target_yaw"] = chosen["target_yaw"]
                    state["tag_time"] = chosen["time"]
                    if mode_now == "MANUAL" and state["record_phase"] == "IDLE":
                        state["last_known_tag_id"] = chosen["id"]
            last_chosen = chosen
            last_other = other
        else:
            if last_chosen is not None and (now - last_chosen["time"]) < 0.35:
                chosen = last_chosen
            elif last_other is not None and (now - last_other["time"]) < 0.35:
                other = last_other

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
        elif other is not None:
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
        ok_jpg, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 60])
        if ok_jpg:
            with frame_cond:
                latest_jpeg = encoded.tobytes()
                latest_frame = frame
                frame_seq += 1
                frame_cond.notify_all()
        with state_lock:
            state["camera_ok"] = True
            state["camera_time"] = now
        time.sleep(0.02)
    if cap is not None:
        cap.release()


# ------------------------- MANUAL DRIVE & API ACTIONS -------------------------
def stop_all_motion():
    with manual_lock:
        prev_dir = manual_ctrl["dir"]
        manual_ctrl["action"] = "stop"
        manual_ctrl["dir"] = 0
        manual_ctrl["hold_yaw"] = None
        manual_ctrl["last_pwm"] = (0, 0)
        manual_ctrl["last_cmd_sent"] = 0.0
    if recorder.active and prev_dir != 0:
        s_now = snapshot()
        recorder.update(s_now["left_ticks"], s_now["right_ticks"], s_now["yaw_deg"], prev_dir)
    send("x")


def handle_manual_action(action: str, speed: int = 150, throttle: float = 0.0, steer: float = 0.0):
    speed = max(100, min(255, int(speed)))
    throttle = max(-1.0, min(1.0, float(throttle)))
    steer = max(-1.0, min(1.0, float(steer)))
    with state_lock:
        if state["mode"] in ("DELIVERING", "DOCKING_0", "RECORD_PREP", "RECORD_DOCKING"):
            return False, "Manual controls locked during autonomous navigation"
        if state["mode"] != "MANUAL":
            state["mode"] = "MANUAL"
            state["active_target_tag_id"] = None
        imu_ready = state["imu_ready"]
        yaw_deg = state["yaw_deg"]

    now = time.monotonic()
    cmd_to_send = None
    guided_args = None
    nudge_dir = None
    nav_update = None
    ok_resp, msg_resp = True, action

    with manual_lock:
        prev_action = manual_ctrl["action"]
        prev_speed = manual_ctrl["speed"]
        prev_pwm = manual_ctrl["last_pwm"]
        prev_dir = manual_ctrl["dir"]
        manual_ctrl["action"] = action
        manual_ctrl["speed"] = speed
        manual_ctrl["throttle"] = throttle
        manual_ctrl["steer"] = steer
        manual_ctrl["last_time"] = now

        if action == "stop":
            manual_ctrl["dir"] = 0
            manual_ctrl["hold_yaw"] = None
            manual_ctrl["last_pwm"] = (0, 0)
            manual_ctrl["last_cmd_sent"] = 0.0
            if prev_action != "stop":
                cmd_to_send = "x"
            nav_update = ("MANUAL_IDLE", None)
            msg_resp = "Stopped"
        elif action == "stick":
            if abs(throttle) < 0.12 and abs(steer) < 0.12:
                manual_ctrl["action"] = "stop"
                manual_ctrl["dir"] = 0
                manual_ctrl["hold_yaw"] = None
                manual_ctrl["last_pwm"] = (0, 0)
                manual_ctrl["last_cmd_sent"] = 0.0
                if prev_action != "stop":
                    cmd_to_send = "x"
                nav_update = ("MANUAL_IDLE", None)
                msg_resp = "Stick centered"
            elif throttle >= 0.12 and abs(steer) < 0.15:
                manual_ctrl["hold_yaw"] = None
                manual_ctrl["dir"] = 1
                fwd_pwm = speed if speed != 150 else MANUAL_FWD_PWM
                l_pwm, r_pwm = fwd_pwm, fwd_pwm
                if (
                    (l_pwm, r_pwm) != prev_pwm
                    or prev_action != "stick"
                    or prev_dir != 1
                    or (now - manual_ctrl["last_cmd_sent"]) >= 0.16
                ):
                    manual_ctrl["last_pwm"] = (l_pwm, r_pwm)
                    manual_ctrl["last_cmd_sent"] = now
                    cmd_to_send = f"c{l_pwm},{r_pwm}"
                nav_update = ("MANUAL_PWM_FWD", None)
                msg_resp = f"Stick Fwd {l_pwm},{r_pwm}"
            elif throttle <= -0.12 and abs(steer) < 0.15:
                manual_ctrl["hold_yaw"] = None
                manual_ctrl["dir"] = -1
                rev_pwm = speed if speed != 150 else MANUAL_FWD_PWM
                l_pwm, r_pwm = -rev_pwm, -rev_pwm
                if (
                    (l_pwm, r_pwm) != prev_pwm
                    or prev_action != "stick"
                    or prev_dir != -1
                    or (now - manual_ctrl["last_cmd_sent"]) >= 0.16
                ):
                    manual_ctrl["last_pwm"] = (l_pwm, r_pwm)
                    manual_ctrl["last_cmd_sent"] = now
                    cmd_to_send = f"c{l_pwm},{r_pwm}"
                nav_update = ("MANUAL_REV", None)
                msg_resp = f"Stick Rev {l_pwm},{r_pwm}"
            elif abs(throttle) < 0.35 and abs(steer) >= 0.15:
                manual_ctrl["hold_yaw"] = None
                manual_ctrl["dir"] = 0
                l_pwm, r_pwm = (MANUAL_TURN_PWM, -MANUAL_TURN_PWM) if steer > 0 else (-MANUAL_TURN_PWM, MANUAL_TURN_PWM)
                if (
                    (l_pwm, r_pwm) != prev_pwm
                    or prev_action != "stick"
                    or (now - manual_ctrl["last_cmd_sent"]) >= 0.16
                ):
                    manual_ctrl["last_pwm"] = (l_pwm, r_pwm)
                    manual_ctrl["last_cmd_sent"] = now
                    cmd_to_send = f"c{l_pwm},{r_pwm}"
                nav_update = ("MANUAL_SPOT_R" if steer > 0 else "MANUAL_SPOT_L", None)
                msg_resp = f"Stick Spin {l_pwm},{r_pwm}"
            else:
                manual_ctrl["hold_yaw"] = None
                manual_ctrl["dir"] = 1 if throttle >= 0 else -1
                inner = 80
                outer = MANUAL_TURN_PWM
                if throttle >= 0:
                    l_pwm, r_pwm = (outer, inner) if steer > 0 else (inner, outer)
                else:
                    l_pwm, r_pwm = (-inner, -outer) if steer > 0 else (-outer, -inner)
                if (
                    (l_pwm, r_pwm) != prev_pwm
                    or prev_action != "stick"
                    or (now - manual_ctrl["last_cmd_sent"]) >= 0.16
                ):
                    manual_ctrl["last_pwm"] = (l_pwm, r_pwm)
                    manual_ctrl["last_cmd_sent"] = now
                    cmd_to_send = f"c{l_pwm},{r_pwm}"
                nav_update = ("MANUAL_STICK", None)
                msg_resp = f"Stick {l_pwm},{r_pwm}"
        else:
            if (
                prev_action == action
                and prev_speed == speed
                and action in ("fwd", "rev", "arc_l", "arc_r", "left", "right")
                and (now - manual_ctrl["last_cmd_sent"]) < 0.16
            ):
                return True, action

            manual_ctrl["last_cmd_sent"] = now
            manual_ctrl["hold_yaw"] = None
            if action == "fwd":
                manual_ctrl["dir"] = 1
                fwd_pwm = speed if speed != 150 else MANUAL_FWD_PWM
                cmd_to_send = f"c{fwd_pwm},{fwd_pwm}"
                nav_update = ("MANUAL_PWM_FWD", None)
                msg_resp = "Forward"
            else:
                if action == "rev":
                    manual_ctrl["dir"] = -1
                    rev_pwm = speed if speed != 150 else MANUAL_FWD_PWM
                    cmd_to_send = f"c-{rev_pwm},-{rev_pwm}"
                    nav_update = ("MANUAL_REV", None)
                elif action == "arc_l":
                    manual_ctrl["dir"] = 1
                    cmd_to_send = f"c80,{MANUAL_TURN_PWM}"
                    nav_update = ("MANUAL_ARC_L", None)
                elif action == "arc_r":
                    manual_ctrl["dir"] = 1
                    cmd_to_send = f"c{MANUAL_TURN_PWM},80"
                    nav_update = ("MANUAL_ARC_R", None)
                elif action == "left":
                    manual_ctrl["dir"] = 0
                    cmd_to_send = f"c-{MANUAL_TURN_PWM},{MANUAL_TURN_PWM}"
                    nav_update = ("MANUAL_SPOT_L", None)
                elif action == "right":
                    manual_ctrl["dir"] = 0
                    cmd_to_send = f"c{MANUAL_TURN_PWM},-{MANUAL_TURN_PWM}"
                    nav_update = ("MANUAL_SPOT_R", None)
                elif action == "nudge_l":
                    manual_ctrl["dir"] = 0
                    manual_ctrl["action"] = "stop"
                    nav_update = ("MANUAL_NUDGE_L", None)
                    nudge_dir = "L"
                elif action == "nudge_r":
                    manual_ctrl["dir"] = 0
                    manual_ctrl["action"] = "stop"
                    nav_update = ("MANUAL_NUDGE_R", None)
                    nudge_dir = "R"
                else:
                    ok_resp, msg_resp = False, f"Unknown manual action: {action}"

    # Release manual_lock BEFORE doing Bridge I/O so stop_all_motion/emergency stop never stalls on manual_lock
    if nav_update is not None:
        set_nav_state(nav_update[0], nav_update[1])
    if guided_args is not None:
        send_guided_drive(guided_args[0], guided_args[1], None, force=True)
    elif cmd_to_send is not None:
        send(cmd_to_send)
    elif nudge_dir is not None:
        threading.Thread(
            target=lambda d=nudge_dir: do_turn(d, 15.0, max_deg=20.0, abort_if_tag_lost=False, check_abort=False),
            daemon=True,
        ).start()
    return ok_resp, msg_resp


# ------------------------- HTTP DASHBOARD + API -------------------------
DASHBOARD_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no" />
  <title>ROVER IIIT-B // RC Controller</title>
  <style>
    :root {
      --bg: #111315;
      --chassis: #181a1d;
      --panel: #202328;
      --well: #131518;
      --border: #323740;
      --text: #eef1f4;
      --muted: #939ba6;
      --ok: #22c55e;
      --warn: #f59e0b;
      --bad: #ef4444;
      --cyan: #0ea5e9;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      padding: 10px 12px;
      font-family: "Segoe UI", system-ui, -apple-system, Roboto, sans-serif;
      background: var(--bg);
      color: var(--text);
    }
    .topbar {
      display: flex;
      justify-content: space-between;
      align-items: center;
      gap: 8px;
      flex-wrap: wrap;
      background: var(--chassis);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 8px 14px;
      margin-bottom: 10px;
    }
    .brand {
      font-weight: 800;
      font-size: 1rem;
      letter-spacing: 0.06em;
      color: var(--text);
    }
    .brand span { color: var(--warn); }
    .pills { display: flex; gap: 6px; flex-wrap: wrap; }
    .pill {
      display: inline-flex;
      align-items: center;
      gap: 5px;
      padding: 4px 10px;
      border-radius: 6px;
      font-size: 0.74rem;
      font-weight: 700;
      letter-spacing: 0.03em;
      background: var(--well);
      border: 1px solid var(--border);
      color: var(--muted);
    }
    .pill .led {
      width: 7px;
      height: 7px;
      border-radius: 50%;
      background: #4b5563;
    }
    .pill.ok { color: #86efac; border-color: #166534; }
    .pill.ok .led { background: var(--ok); box-shadow: 0 0 6px var(--ok); }
    .pill.warn { color: #fde68a; border-color: #92400e; }
    .pill.warn .led { background: var(--warn); box-shadow: 0 0 6px var(--warn); }
    .pill.bad { color: #fca5a5; border-color: #991b1b; }
    .pill.bad .led { background: var(--bad); box-shadow: 0 0 6px var(--bad); }

    /* 3-Column RC Controller Deck */
    .deck {
      display: grid;
      grid-template-columns: 270px minmax(360px, 1fr) 270px;
      gap: 10px;
      align-items: stretch;
    }
    @media (max-width: 1120px) {
      .deck { grid-template-columns: 1fr; }
    }
    .wing {
      display: flex;
      flex-direction: column;
      gap: 10px;
    }
    .panel {
      background: var(--chassis);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 10px 12px;
    }
    .panel-title {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin: 0 0 8px 0;
      font-size: 0.75rem;
      font-weight: 800;
      text-transform: uppercase;
      letter-spacing: 0.08em;
      color: var(--cyan);
    }

    /* Tactile 3D Hardware Buttons */
    button {
      position: relative;
      background: linear-gradient(180deg, #2b3038 0%, #20242a 100%);
      color: var(--text);
      border: 1px solid #3f4652;
      border-radius: 7px;
      padding: 8px 12px;
      font-size: 0.8rem;
      font-weight: 700;
      cursor: pointer;
      user-select: none;
      box-shadow: 0 3px 0 #0a0b0d;
      transition: transform 0.06s ease, box-shadow 0.06s ease, border-color 0.12s ease, background 0.12s ease;
    }
    button:hover:not(:disabled) { background: linear-gradient(180deg, #353b45 0%, #262a32 100%); border-color: #5a6475; }
    button:active:not(:disabled), button.clicked {
      transform: translateY(2px);
      box-shadow: 0 1px 0 #0a0b0d;
    }
    button.clicked {
      outline: 2px solid #ffffff;
      outline-offset: 1px;
      filter: brightness(1.3);
    }
    button.is-active {
      border-color: var(--cyan);
      box-shadow: 0 3px 0 #0a0b0d, 0 0 10px rgba(14, 165, 233, 0.35);
      background: linear-gradient(180deg, #0c4a6e 0%, #082f49 100%);
      color: #e0f2fe;
    }
    button.btn-go {
      background: linear-gradient(180deg, #16a34a 0%, #15803d 100%);
      border-color: #4ade80;
      color: #fff;
    }
    button.btn-go:hover:not(:disabled) { background: linear-gradient(180deg, #22c55e 0%, #16a34a 100%); }
    button.btn-amber {
      background: linear-gradient(180deg, #d97706 0%, #b45309 100%);
      border-color: #fbbf24;
      color: #fff;
    }
    button.btn-amber:hover:not(:disabled) { background: linear-gradient(180deg, #f59e0b 0%, #d97706 100%); }
    button.btn-blue {
      background: linear-gradient(180deg, #0284c7 0%, #0369a1 100%);
      border-color: #38bdf8;
      color: #fff;
    }
    button.btn-stop {
      background: linear-gradient(180deg, #dc2626 0%, #991b1b 100%);
      border-color: #f87171;
      color: #fff;
      font-size: 0.9rem;
      letter-spacing: 0.06em;
    }
    button.btn-stop:hover:not(:disabled) { background: linear-gradient(180deg, #ef4444 0%, #b91c1c 100%); }
    button:disabled { opacity: 0.35; cursor: not-allowed; }

    /* Dual Joysticks */
    .stick-card {
      display: flex;
      flex-direction: column;
      align-items: center;
      padding: 12px;
    }
    .stick-well {
      position: relative;
      width: 176px;
      height: 176px;
      border-radius: 50%;
      background: radial-gradient(circle at center, #1b1e24 0%, #101215 75%, #0a0b0d 100%);
      border: 2px solid #373d47;
      box-shadow: inset 0 4px 14px rgba(0, 0, 0, 0.85);
      touch-action: none;
      cursor: grab;
      margin: 6px 0;
    }
    .stick-well.locked {
      opacity: 0.35;
      pointer-events: none;
    }
    .stick-cross-h, .stick-cross-v {
      position: absolute;
      background: #2b303a;
      pointer-events: none;
    }
    .stick-cross-h { left: 14px; right: 14px; top: 50%; height: 1px; }
    .stick-cross-v { top: 14px; bottom: 14px; left: 50%; width: 1px; }
    .stick-axis-lbl {
      position: absolute;
      font-size: 0.65rem;
      font-weight: 800;
      color: #6b7280;
      pointer-events: none;
      letter-spacing: 0.05em;
    }
    .stick-knob {
      position: absolute;
      width: 56px;
      height: 56px;
      left: 50%;
      top: 50%;
      margin-left: -28px;
      margin-top: -28px;
      border-radius: 50%;
      background: radial-gradient(circle at 35% 30%, #4b5563 0%, #272c35 55%, #16181d 100%);
      border: 2px solid #6b7280;
      box-shadow: 0 5px 10px rgba(0, 0, 0, 0.75);
      pointer-events: none;
      transition: border-color 0.1s ease;
    }
    .stick-knob.live {
      border-color: var(--cyan);
      box-shadow: 0 5px 12px rgba(0, 0, 0, 0.8), 0 0 12px rgba(14, 165, 233, 0.55);
    }
    .stick-readout {
      font-family: ui-monospace, Consolas, monospace;
      font-size: 0.82rem;
      font-weight: 700;
      color: var(--text);
      margin-top: 2px;
    }

    /* Center FPV Camera Frame */
    .fpv-box {
      position: relative;
      background: #000;
      border: 2px solid #2e343d;
      border-radius: 8px;
      overflow: hidden;
    }
    .fpv-box img {
      width: 100%;
      max-height: 390px;
      object-fit: contain;
      display: block;
    }
    .fpv-hud {
      position: absolute;
      bottom: 8px;
      right: 10px;
      background: rgba(17, 19, 21, 0.82);
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 4px 9px;
      font-family: ui-monospace, Consolas, monospace;
      font-size: 0.76rem;
      font-weight: 700;
      color: #fde68a;
    }

    /* Telemetry Tables & Inputs */
    table { width: 100%; border-collapse: collapse; font-size: 0.8rem; }
    td { padding: 3px 0; border-bottom: 1px solid #262a31; }
    td:first-child { color: var(--muted); }
    td:last-child { text-align: right; font-family: ui-monospace, Consolas, monospace; font-weight: 700; }
    tr:last-child td { border-bottom: none; }

    .ctrl-grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(115px, 1fr));
      gap: 7px;
      margin-top: 8px;
    }
    .row { display: flex; gap: 7px; flex-wrap: wrap; align-items: center; margin-top: 8px; }
    input, select {
      background: var(--well);
      color: var(--text);
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 7px 9px;
      font-size: 0.82rem;
      font-weight: 600;
    }
    .small { font-size: 0.75rem; color: var(--muted); }
    .banner {
      background: var(--well);
      border: 1px solid var(--border);
      border-radius: 7px;
      padding: 7px 10px;
      margin-top: 8px;
      font-size: 0.8rem;
      display: flex;
      justify-content: space-between;
      align-items: center;
      gap: 8px;
      flex-wrap: wrap;
    }
    .route-item {
      display: flex;
      justify-content: space-between;
      align-items: center;
      padding: 4px 0;
      border-bottom: 1px solid #262a31;
      font-size: 0.76rem;
    }
    .route-item:last-child { border-bottom: none; }
    .sonar-bars {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 6px;
      margin-top: 4px;
    }
    .sonar-cell {
      background: var(--well);
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 6px 4px;
      text-align: center;
    }
    .sonar-cell .lbl { font-size: 0.66rem; color: var(--muted); text-transform: uppercase; }
    .sonar-cell .val { font-family: ui-monospace, Consolas, monospace; font-size: 0.86rem; font-weight: 800; margin-top: 2px; }
    .modal-backdrop {
      position: fixed;
      inset: 0;
      background: rgba(0, 0, 0, 0.72);
      display: none;
      align-items: center;
      justify-content: center;
      z-index: 9999;
      padding: 16px;
    }
    .modal-backdrop.open { display: flex; }
    .modal-card {
      background: var(--panel);
      border: 2px solid var(--ok);
      border-radius: 12px;
      padding: 20px 24px;
      max-width: 360px;
      width: 100%;
      text-align: center;
      box-shadow: 0 18px 40px rgba(0, 0, 0, 0.75);
    }
    .modal-card h3 { margin: 0 0 8px 0; color: #4ade80; font-size: 1.15rem; letter-spacing: 0.04em; }
    .modal-card p { margin: 0 0 16px 0; color: var(--text); font-size: 0.92rem; }
  </style>
</head>
<body>
  <div class="topbar">
    <div class="brand">ROVER IIIT-B <span>//</span> MED-DELIVERY RC</div>
    <div class="pills">
      <span id="pill-mode" class="pill"><span class="led"></span>MODE: --</span>
      <span id="pill-nav" class="pill"><span class="led"></span>NAV: --</span>
      <span id="pill-imu" class="pill"><span class="led"></span>IMU: --</span>
      <span id="pill-cam" class="pill"><span class="led"></span>CAM: --</span>
      <span id="pill-lock" class="pill"><span class="led"></span>BOX: --</span>
      <span id="pill-bay" class="pill"><span class="led"></span>BAY: --</span>
      <a href="/nurse" style="color:#7dd3fc; text-decoration:none; font-size:0.74rem; font-weight:700; padding:4px 10px; border:1px solid #0369a1; border-radius:6px; background:#0c4a6e33;">NURSE PORTAL</a>
    </div>
  </div>

  <div class="deck">
    <!-- LEFT WING: THROTTLE JOYSTICK + DRIVE TELEMETRY -->
    <div class="wing">
      <div class="panel stick-card">
        <div class="panel-title" style="width:100%;">
          <span>Left Stick &bull; Throttle</span>
          <span id="thr_lock" style="color:var(--warn);"></span>
        </div>
        <div class="stick-well" id="joy_left">
          <div class="stick-cross-h"></div>
          <div class="stick-cross-v"></div>
          <span class="stick-axis-lbl" style="top:6px; left:50%; transform:translateX(-50%);">FWD (W)</span>
          <span class="stick-axis-lbl" style="bottom:6px; left:50%; transform:translateX(-50%);">REV (S)</span>
          <div class="stick-knob" id="knob_left"></div>
        </div>
        <div class="stick-readout" id="thr_readout">THR: 0%</div>
        <div class="row" style="width:100%; margin-top:8px;">
          <span class="small">MAX PWM <strong id="speed_val" style="color:var(--text);">150</strong></span>
          <input type="range" id="drive_speed" min="110" max="220" value="150"
            oninput="document.getElementById('speed_val').textContent=this.value" style="flex:1;" />
        </div>
      </div>

      <div class="panel">
        <div class="panel-title"><span>Ultrasonic Array</span><span id="telemetry_age_s" class="small">--</span></div>
        <div class="sonar-bars">
          <div class="sonar-cell"><div class="lbl">Left</div><div class="val" id="left_cm">--</div></div>
          <div class="sonar-cell"><div class="lbl">Center</div><div class="val" id="center_cm">--</div></div>
          <div class="sonar-cell"><div class="lbl">Right</div><div class="val" id="right_cm">--</div></div>
        </div>
      </div>

      <div class="panel">
        <div class="panel-title"><span>Drive &amp; Encoders</span><span id="motion_state" class="small">--</span></div>
        <table>
          <tr><td>Ticks (L / R)</td><td id="ticks">--</td></tr>
          <tr><td>RPM (L / R)</td><td id="rpm">--</td></tr>
          <tr><td>MCU Distance</td><td id="distance_cm">--</td></tr>
          <tr><td>MCU Bridge</td><td id="mcu_seen">--</td></tr>
        </table>
      </div>
    </div>

    <!-- CENTER CONSOLE: FPV CAMERA PREVIEW + TACTILE COMMAND DECK -->
    <div class="wing">
      <div class="panel" style="padding:10px;">
        <div class="panel-title">
          <span>FPV Camera Feed (/video)</span>
          <span id="camera_age_s" class="small">--</span>
        </div>
        <div class="fpv-box">
          <img src="/video" alt="Rover Camera Stream" />
          <div class="fpv-hud" id="fpv_hud">TAG: -- | -- deg | -- cm</div>
        </div>

        <div class="ctrl-grid">
          <button class="btn-stop" id="btn_stop" onclick="ack(this); emergencyStop()">STOP (SPACE)</button>
          <button id="btn_dock0" class="btn-blue" onclick="ack(this); dockTag0()">DOCK (TAG 0)</button>
          <button id="btn_rec_start" class="btn-amber" onclick="ack(this); startRec()" disabled>REC PATH</button>
          <button id="btn_rec_cancel" class="btn-stop" onclick="ack(this); cancelRec()" style="display:none;">CANCEL REC</button>
          <button id="btn_lock" onclick="ack(this); setLock(true)">LOCK BOX</button>
          <button id="btn_unlock" class="btn-amber" onclick="ack(this); setLock(false)">UNLOCK BOX</button>
        </div>

        <div class="banner">
          <div>
            <span class="small">DISPATCH:</span>
            <strong id="delivery_status">IDLE</strong>
            <span class="small" id="delivery_step"></span>
          </div>
          <div class="row" style="margin-top:0;">
            <select id="deliver_dest" style="min-width:145px;"></select>
            <button id="btn_deliver" class="btn-go" onclick="ack(this); dispatchDelivery()">DELIVER</button>
            <button id="btn_return" class="btn-blue" onclick="ack(this); dispatchReturn()">RETURN (0)</button>
          </div>
        </div>

        <div class="banner" id="bay_panel">
          <div style="flex:1; min-width:200px;">
            <span class="small">SMART BAY (ESP32):</span>
            <strong id="bay_order_summary">No active nurse order</strong>
            <div class="small" id="bay_uid_note"></div>
          </div>
          <div class="row" style="margin-top:0;">
            <input type="text" id="esp32_url" placeholder="http://rover-box.local" style="width:170px;" />
            <button onclick="ack(this); saveEsp32Url()">SET BAY URL</button>
            <button id="btn_ord_dispatch" class="btn-amber" style="display:none;" onclick="ack(this); dispatchActiveOrder()">LOCK &amp; DISPATCH</button>
            <button id="btn_ord_done" class="btn-go" style="display:none;" onclick="ack(this); completeActivePickup()">DONE &amp; RETURN</button>
            <button id="btn_ord_cancel" class="btn-stop" style="display:none;" onclick="ack(this); cancelActiveOrder()">CANCEL</button>
          </div>
        </div>
      </div>

      <div class="panel">
        <div class="panel-title">
          <span>Teach &amp; Repeat Route Recorder (From Tag 0)</span>
          <span id="rec_cur_tag" class="small" style="color:var(--text);">--</span>
        </div>
        <div class="row" style="margin-top:0;">
          <span class="small">Status: <strong id="rec_status">DOCK TAG 0 FIRST</strong></span>
          <span class="small" style="margin-left:auto;" id="rec_live_stats">Click DOCK (TAG 0) to begin.</span>
        </div>
        <div id="rec_save_box" style="margin-top:8px; padding-top:8px; border-top:1px solid var(--border); opacity:0.45;">
          <div class="row" style="margin-top:0;">
            <input type="number" id="rec_to_tag" placeholder="Dest Tag ID" style="width:98px;" disabled />
            <input type="text" id="rec_name" placeholder="Room Name (e.g. Room 101)" style="flex:1; min-width:130px;" disabled />
            <label class="small"><input type="checkbox" id="rec_is_room" checked disabled /> Room</label>
            <button id="btn_rec_save" class="btn-go" onclick="ack(this); saveRec()" disabled>SAVE ROOM &amp; PATH</button>
          </div>
        </div>
        <div style="margin-top:8px; max-height:125px; overflow-y:auto;" id="map_list"></div>
      </div>
    </div>

    <!-- RIGHT WING: STEERING JOYSTICK + IMU / TAG TELEMETRY -->
    <div class="wing">
      <div class="panel stick-card">
        <div class="panel-title" style="width:100%;">
          <span>Right Stick &bull; Steering</span>
          <span id="str_lock" style="color:var(--warn);"></span>
        </div>
        <div class="stick-well" id="joy_right">
          <div class="stick-cross-h"></div>
          <div class="stick-cross-v"></div>
          <span class="stick-axis-lbl" style="left:8px; top:50%; transform:translateY(-50%);">LEFT (A)</span>
          <span class="stick-axis-lbl" style="right:8px; top:50%; transform:translateY(-50%);">RIGHT (D)</span>
          <div class="stick-knob" id="knob_right"></div>
        </div>
        <div class="stick-readout" id="str_readout">STR: 0%</div>
        <div class="row" style="width:100%; justify-content:center;">
          <button class="manual-btn" style="flex:1;" onclick="ack(this); sendOnce('nudge_l')">-15&deg; TRIM L</button>
          <button class="manual-btn" style="flex:1;" onclick="ack(this); sendOnce('nudge_r')">+15&deg; TRIM R</button>
        </div>
      </div>

      <div class="panel">
        <div class="panel-title"><span>IMU Heading</span><span id="nav_state" class="small">--</span></div>
        <table>
          <tr><td>IMU Yaw</td><td id="yaw_deg">--</td></tr>
          <tr><td>Target Yaw</td><td id="nav_target_yaw">--</td></tr>
          <tr><td>Yaw Error</td><td id="yaw_error_deg">--</td></tr>
        </table>
      </div>

      <div class="panel">
        <div class="panel-title"><span>AprilTag Tracker</span><span id="tag_vis" class="small">--</span></div>
        <table>
          <tr><td>Tag ID / Age</td><td><span id="tag_id">--</span> / <span id="tag_age_s">--</span></td></tr>
          <tr><td>Bearing</td><td id="tag_bearing">--</td></tr>
          <tr><td>Distance</td><td id="tag_distance">--</td></tr>
          <tr><td>Visible Tags</td><td id="visible_tags">--</td></tr>
          <tr><td>Last MCU Event</td><td id="last_event">--</td></tr>
        </table>
      </div>
    </div>
  </div>

    <div id="arrived_modal" class="modal-backdrop">
      <div class="modal-card">
        <h3>DESTINATION REACHED</h3>
        <p id="arrived_msg">Reached destination.</p>
        <button class="btn-go" onclick="closeArrivedModal()" style="min-width:110px;">OK</button>
      </div>
    </div>

    <script>
    const fmt = (v, unit = "", dec = 1) =>
      v === null || v === undefined ? "--" : `${Number(v).toFixed(dec)}${unit}`;
    const fmtSonar = (v) =>
      v === null || v === undefined ? "--" : (v >= 300 ? ">=300" : `${v} cm`);
    const motionLabel = (m) =>
      m === 0 ? "IDLE (0)" : m === 1 ? "TURN (1)" : m === 2 ? "DRIVE (2)" : "--";

    function ack(btn) {
      if (!btn) return;
      btn.classList.remove("clicked");
      void btn.offsetWidth;
      btn.classList.add("clicked");
      setTimeout(() => btn.classList.remove("clicked"), 240);
    }

    function setPill(id, text, cls) {
      const el = document.getElementById(id);
      el.innerHTML = `<span class="led"></span>${text}`;
      el.className = "pill " + cls;
    }

    async function postApi(url, body, timeoutMs = 1500) {
      const ctrl = new AbortController();
      const timer = setTimeout(() => ctrl.abort(), timeoutMs);
      try {
        const r = await fetch(url, {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(body || {}),
          signal: ctrl.signal,
        });
        return await r.json();
      } catch (e) {
        return { ok: false, error: String(e) };
      } finally {
        clearTimeout(timer);
      }
    }

    // Coalesce manual joystick/key requests so browser HTTP sockets never back up behind /status/stop
    let manualInFlight = false;
    let pendingManual = null;
    async function enqueueManual(payload, immediateStop = false) {
      if (immediateStop) {
        pendingManual = null;
        return postApi("/api/manual", payload, 1500);
      }
      if (manualInFlight) {
        pendingManual = payload;
        return;
      }
      manualInFlight = true;
      let cur = payload;
      try {
        while (cur) {
          await postApi("/api/manual", cur, 1200);
          cur = pendingManual;
          pendingManual = null;
        }
      } finally {
        manualInFlight = false;
      }
    }

    let manualAllowed = true;
    const stick = { throttle: 0.0, steer: 0.0 };
    let stickHeartbeat = null;
    let lastStickSent = { t: 0, s: 0, ts: 0 };

    function updateStickVisuals() {
      const maxPx = 56;
      const kl = document.getElementById("knob_left");
      const kr = document.getElementById("knob_right");
      kl.style.transform = `translate(0px, ${-stick.throttle * maxPx}px)`;
      kr.style.transform = `translate(${stick.steer * maxPx}px, 0px)`;
      kl.classList.toggle("live", Math.abs(stick.throttle) >= 0.12);
      kr.classList.toggle("live", Math.abs(stick.steer) >= 0.12);
      document.getElementById("thr_readout").textContent = `THR: ${Math.round(stick.throttle * 100)}%`;
      document.getElementById("str_readout").textContent = `STR: ${Math.round(stick.steer * 100)}%`;
    }

    function pushStick(force = false) {
      if (!manualAllowed) return;
      const now = performance.now();
      const active = Math.abs(stick.throttle) >= 0.12 || Math.abs(stick.steer) >= 0.12;
      const changed = Math.abs(stick.throttle - lastStickSent.t) >= 0.08 || Math.abs(stick.steer - lastStickSent.s) >= 0.08;
      if (force || changed || (active && now - lastStickSent.ts >= 200)) {
        const speed = Number(document.getElementById("drive_speed").value || 150);
        lastStickSent = { t: stick.throttle, s: stick.steer, ts: now };
        if (active) {
          enqueueManual({ action: "stick", speed, throttle: stick.throttle, steer: stick.steer }, false);
        } else {
          enqueueManual({ action: "stop", speed }, false);
        }
      }
      if (active && !stickHeartbeat) {
        stickHeartbeat = setInterval(() => pushStick(false), 200);
      } else if (!active && stickHeartbeat) {
        clearInterval(stickHeartbeat);
        stickHeartbeat = null;
      }
    }

    function bindJoystick(wellId, axis) {
      const well = document.getElementById(wellId);
      let dragging = false;
      const setFromPointer = (clientX, clientY, immediate = false) => {
        if (!manualAllowed) return;
        const rect = well.getBoundingClientRect();
        const cx = rect.left + rect.width / 2;
        const cy = rect.top + rect.height / 2;
        const maxR = rect.width * 0.34;
        if (axis === "y") {
          stick.throttle = Math.max(-1, Math.min(1, -(clientY - cy) / maxR));
        } else {
          stick.steer = Math.max(-1, Math.min(1, (clientX - cx) / maxR));
        }
        updateStickVisuals();
        pushStick(immediate);
      };
      const release = () => {
        if (!dragging) return;
        dragging = false;
        if (axis === "y") stick.throttle = 0;
        else stick.steer = 0;
        updateStickVisuals();
        pushStick(true);
      };
      well.addEventListener("pointerdown", (e) => {
        if (!manualAllowed) return;
        dragging = true;
        well.setPointerCapture(e.pointerId);
        setFromPointer(e.clientX, e.clientY, true);
      });
      well.addEventListener("pointermove", (e) => { if (dragging) setFromPointer(e.clientX, e.clientY); });
      well.addEventListener("pointerup", release);
      well.addEventListener("pointercancel", release);
    }
    bindJoystick("joy_left", "y");
    bindJoystick("joy_right", "x");

    function sendOnce(action) {
      if (!manualAllowed && action !== "stop") return;
      const speed = Number(document.getElementById("drive_speed").value || 150);
      postApi("/api/manual", { action, speed });
    }

    function emergencyStop() {
      pendingManual = null;
      stick.throttle = 0;
      stick.steer = 0;
      keysDown.clear();
      updateStickVisuals();
      if (stickHeartbeat) { clearInterval(stickHeartbeat); stickHeartbeat = null; }
      postApi("/api/mode", { mode: "MANUAL" }, 1500);
      enqueueManual({ action: "stop", speed: 150 }, true);
    }

    function setMode(mode) { postApi("/api/mode", { mode }); }
    function setLock(lock) { postApi("/api/lock", { lock }); }
    function setAutoDock(enabled) { postApi("/api/record/config", { auto_dock_next: enabled }); }

    async function dispatchDelivery() {
      const dest = Number(document.getElementById("deliver_dest").value);
      if (Number.isNaN(dest)) return alert("No saved room selected.");
      const res = await postApi("/api/deliver", { dest_tag: dest });
      if (!res.ok) {
        document.getElementById("delivery_status").textContent = "CANNOT START";
        document.getElementById("delivery_step").textContent = ` — ${res.error || "Unknown error"}`;
        alert(res.error || "Delivery failed to start");
      }
    }
    async function dispatchReturn() {
      const res = await postApi("/api/deliver", { dest_tag: 0 });
      if (!res.ok) {
        document.getElementById("delivery_status").textContent = "CANNOT START";
        document.getElementById("delivery_step").textContent = ` — ${res.error || "Unknown error"}`;
        alert(res.error || "Return failed to start");
      }
    }

    async function dockTag0() {
      const res = await postApi("/api/dock0", {});
      if (!res.ok) alert(res.error || "Cannot start Tag 0 docking");
    }

    let esp32UrlInit = false;
    async function saveEsp32Url() {
      const url = document.getElementById("esp32_url").value.trim();
      const res = await postApi("/api/esp32/config", { url }, 3000);
      if (!res.ok) alert(res.error || "Failed to reach ESP32 at " + url);
    }
    async function dispatchActiveOrder() {
      const res = await postApi("/api/orders/dispatch", {}, 3000);
      if (!res.ok) alert(res.error || "Failed to dispatch order");
    }
    async function completeActivePickup() {
      const res = await postApi("/api/orders/complete_pickup", {}, 3000);
      if (!res.ok) alert(res.error || "Failed to complete pickup");
    }
    async function cancelActiveOrder() {
      if (!confirm("Cancel the active medicine order?")) return;
      await postApi("/api/orders/cancel", {}, 3000);
    }

    async function startRec() {
      const res = await postApi("/api/record/start", { from_tag: 0, skip_dock: true });
      if (!res.ok) alert(res.error || "Cannot start recording");
    }
    function cancelRec() { postApi("/api/record/stop", { save: false }); }
    async function saveRec() {
      const tt = document.getElementById("rec_to_tag").value;
      const name = document.getElementById("rec_name").value.trim();
      const isRoom = document.getElementById("rec_is_room").checked;
      if (tt === "") return alert("Enter Destination Tag ID (or hold the tag in view).");
      const res = await postApi("/api/record/stop", {
        save: true,
        to_tag: Number(tt),
        name: name || `Room ${tt}`,
        is_room: isRoom,
      });
      if (!res.ok) {
        alert(res.error || "Save failed");
        return;
      }
      document.getElementById("rec_name").value = "";
      document.getElementById("rec_to_tag").value = "";
    }
    let lastArrivedSeq = null;
    function closeArrivedModal() {
      document.getElementById("arrived_modal").classList.remove("open");
    }
    function deleteNode(tagId) {
      if (confirm(`Delete Tag ${tagId} and its routes?`)) {
        postApi("/api/map/delete_node", { tag_id: tagId });
      }
    }

    const keysDown = new Set();
    function syncKeyboardSticks() {
      if (!manualAllowed) return;
      let t = 0, s = 0;
      if (keysDown.has("w") || keysDown.has("arrowup") || keysDown.has("q") || keysDown.has("e")) t += 1;
      if (keysDown.has("s") || keysDown.has("arrowdown")) t -= 1;
      if (keysDown.has("d") || keysDown.has("arrowright") || keysDown.has("e")) s += 1;
      if (keysDown.has("a") || keysDown.has("arrowleft") || keysDown.has("q")) s -= 1;
      stick.throttle = Math.max(-1, Math.min(1, t));
      stick.steer = Math.max(-1, Math.min(1, s));
      updateStickVisuals();
      pushStick(true);
    }
    window.addEventListener("keydown", (ev) => {
      if (["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement.tagName)) return;
      if (ev.code === "Space") { ev.preventDefault(); ack(document.getElementById("btn_stop")); emergencyStop(); return; }
      const k = ev.key.toLowerCase();
      if (["w", "a", "s", "d", "q", "e", "arrowup", "arrowdown", "arrowleft", "arrowright"].includes(k)) {
        ev.preventDefault();
        if (!keysDown.has(k)) { keysDown.add(k); syncKeyboardSticks(); }
      }
    });
    window.addEventListener("keyup", (ev) => {
      const k = ev.key.toLowerCase();
      if (keysDown.delete(k)) syncKeyboardSticks();
    });
    window.addEventListener("blur", () => {
      if (keysDown.size) { keysDown.clear(); syncKeyboardSticks(); }
    });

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
        (n.tag_id !== 0 ? `<button onclick="deleteNode(${n.tag_id})" style="padding:2px 7px;font-size:0.7rem;">Del</button>` : "") +
        `</div>`
      ).join("");
      html += edges.map((e) => {
        const ts = e.turn_side === "L" ? ", Turn L" : (e.turn_side === "R" ? ", Turn R" : "");
        return `<div class="route-item" style="color:var(--muted);">` +
          `<span>Tag ${e.from_tag} &rarr; Tag ${e.to_tag} (${e.segments_count} segs, ${e.total_cm} cm${ts}${e.auto_reverse ? ", auto-rev" : ""})</span></div>`;
      }).join("");
      listEl.innerHTML = html || `<div class="small">No rooms recorded yet.</div>`;
    }

    async function poll() {
      const ctrl = new AbortController();
      const timer = setTimeout(() => ctrl.abort(), 1500);
      try {
        const r = await fetch("/status", { cache: "no-store", signal: ctrl.signal });
        const d = await r.json();

        setPill("pill-mode", `MODE: ${d.mode}`, d.mode === "DELIVERING" ? "warn" : "ok");
        const navCls = ["IMU_TRACKING", "ARRIVED", "MANUAL_IDLE", "MANUAL_IMU_FWD", "MANUAL_STICK"].includes(d.nav_state)
          ? "ok" : (d.nav_state === "IMU_COASTING" ? "warn" : "bad");
        setPill("pill-nav", `NAV: ${d.nav_state || "--"}`, navCls);
        setPill("pill-imu", `IMU: ${d.imu_ready ? "READY" : "NOT READY"}`, d.imu_ready ? "ok" : "bad");
        setPill("pill-cam", `CAM: ${d.camera_ok ? "LIVE" : "DOWN"}`, d.camera_ok ? "ok" : "bad");
        setPill("pill-lock", `BOX: ${d.lock_locked ? "LOCKED" : "UNLOCKED"}`, d.lock_locked ? "ok" : "warn");

        const esp = d.esp32 || {};
        setPill("pill-bay", esp.online ? `BAY: ${esp.state}` : "BAY: OFFLINE", esp.online ? "ok" : "bad");
        const urlInp = document.getElementById("esp32_url");
        if (!esp32UrlInit && esp.base_url && document.activeElement !== urlInp) {
          urlInp.value = esp.base_url;
          esp32UrlInit = true;
        }
        const ord = d.active_order;
        const orderBusy = Boolean(ord);
        document.getElementById("btn_ord_dispatch").style.display = (ord && ord.phase === "PHARMACY_LOAD") ? "inline-block" : "none";
        document.getElementById("btn_ord_done").style.display = (ord && ord.phase === "OPEN_PICKUP") ? "inline-block" : "none";
        document.getElementById("btn_ord_cancel").style.display = ord ? "inline-block" : "none";
        document.getElementById("bay_order_summary").textContent = ord
          ? `${ord.order_id} [${ord.phase}] - ${ord.emp_id} -> ${ord.dest_name}`
          : "No active nurse order (Open /nurse to order)";
        document.getElementById("bay_uid_note").textContent = esp.online
          ? `ESP32 ${esp.base_url} | Last UID: ${esp.last_uid || "--"}`
          : `ESP32 unreachable (${esp.base_url})`;

        document.getElementById("btn_lock").classList.toggle("is-active", Boolean(d.lock_locked));
        document.getElementById("btn_unlock").classList.toggle("is-active", !d.lock_locked);

        document.getElementById("delivery_status").textContent = d.delivery_status || "IDLE";
        document.getElementById("delivery_step").textContent = d.delivery_step ? ` — ${d.delivery_step}` : "";

        const curTag = d.tag_fresh ? d.tag_id : d.last_known_tag_id;
        document.getElementById("rec_cur_tag").textContent = curTag !== null && curTag !== undefined ? `Last/Cur: Tag ${curTag}` : "--";
        const recPhase = d.record_phase || "IDLE";
        const recBusy = recPhase !== "IDLE";
        const isDocked0 = Boolean(d.docked_tag0);
        const isDelivering = d.mode === "DELIVERING";
        const isAutoDock = d.mode === "DOCKING_0" || d.mode === "RECORD_DOCKING" || d.mode === "ORDER_BASE_DOCK" || recPhase === "DOCKING_0" || recPhase === "AUTO_DOCKING";
        const hasRooms = (d.map?.nodes || []).some((n) => n.is_room || n.tag_id !== 0);

        // Mutual exclusion across DOCK (Tag 0), REC, DELIVER, and Nurse Orders
        document.getElementById("btn_dock0").disabled = isDelivering || isAutoDock || recBusy || isDocked0 || orderBusy;
        document.getElementById("btn_dock0").classList.toggle("is-active", isDocked0 || recPhase === "DOCKING_0");
        document.getElementById("btn_rec_start").disabled = isDelivering || isAutoDock || recBusy || !isDocked0 || orderBusy;
        document.getElementById("btn_rec_start").style.display = recPhase === "RECORDING" || recPhase === "AUTO_DOCKING" || recPhase === "READY_TO_SAVE" ? "none" : "inline-block";
        document.getElementById("btn_rec_cancel").style.display = recPhase === "RECORDING" || recPhase === "AUTO_DOCKING" || recPhase === "READY_TO_SAVE" ? "inline-block" : "none";
        document.getElementById("btn_deliver").disabled = isDelivering || isAutoDock || recBusy || !hasRooms || orderBusy;
        document.getElementById("btn_return").disabled = isDelivering || isAutoDock || recBusy || !hasRooms || orderBusy;

        manualAllowed = d.mode === "MANUAL" && !isAutoDock && !isDelivering && !orderBusy;
        document.getElementById("joy_left").classList.toggle("locked", !manualAllowed);
        document.getElementById("joy_right").classList.toggle("locked", !manualAllowed);
        document.querySelectorAll(".manual-btn").forEach((b) => { b.disabled = !manualAllowed; });
        const lockTxt = manualAllowed ? "" : `LOCKED (${d.mode})`;
        document.getElementById("thr_lock").textContent = lockTxt;
        document.getElementById("str_lock").textContent = lockTxt;
        if (!manualAllowed && (stick.throttle !== 0 || stick.steer !== 0)) {
          stick.throttle = 0; stick.steer = 0;
          updateStickVisuals();
          if (stickHeartbeat) { clearInterval(stickHeartbeat); stickHeartbeat = null; }
        }

        const phaseLabels = {
          IDLE: d.record_note || (isDocked0 ? "DOCKED AT TAG 0 — CLICK REC PATH" : "DOCK TAG 0 TO UNLOCK REC"),
          DOCKING_0: "DOCKING TO TAG 0...",
          RECORDING: "RECORDING FROM TAG 0 — STEER TO NEXT TAG",
          AUTO_DOCKING: `TAG ${d.record_target_tag} IN FRAME — AUTO-DOCKING...`,
          READY_TO_SAVE: `DOCKED AT TAG ${d.record_target_tag} — ENTER NAME & SAVE`,
        };
        document.getElementById("rec_status").textContent = phaseLabels[recPhase] || recPhase;
        document.getElementById("rec_status").style.color = (recPhase === "READY_TO_SAVE" || isDocked0)
          ? "#22c55e"
          : (recBusy || isDelivering ? "#f59e0b" : (d.record_note ? "#ef4444" : "var(--muted)"));

        const canSave = recPhase === "READY_TO_SAVE";
        document.getElementById("btn_rec_save").disabled = !canSave;
        document.getElementById("rec_to_tag").disabled = !canSave;
        document.getElementById("rec_name").disabled = !canSave;
        document.getElementById("rec_is_room").disabled = !canSave;
        document.getElementById("rec_save_box").style.opacity = canSave ? "1" : "0.45";

        if (recPhase === "RECORDING" || recPhase === "AUTO_DOCKING" || recPhase === "READY_TO_SAVE") {
          const segCount = d.pending_save_edge ? d.pending_save_edge.segments.length : (d.recording?.segments_count || 0);
          const pendingCm = d.pending_save_edge ? 0 : (d.recording?.pending_cm || 0);
          const totCm = d.pending_save_edge
            ? d.pending_save_edge.segments.reduce((a, s) => a + s.cm, 0).toFixed(1)
            : (d.recording?.total_cm || 0);
          document.getElementById("rec_live_stats").textContent =
            `Traced: ${totCm} cm (active ${pendingCm} cm) | Segments: ${segCount}`;
          const toInp = document.getElementById("rec_to_tag");
          if (document.activeElement !== toInp && d.record_target_tag !== null && d.record_target_tag !== undefined) {
            toInp.value = d.record_target_tag;
          }
        } else {
          document.getElementById("rec_live_stats").textContent = isDocked0
            ? "Tag 0 docked. Click REC PATH and drive until the next tag enters frame."
            : "Click DOCK (TAG 0) first to calibrate start position.";
        }

        const arrSeq = Number(d.delivery_arrived_seq || 0);
        if (lastArrivedSeq === null) {
          lastArrivedSeq = arrSeq;
        } else if (arrSeq > lastArrivedSeq) {
          lastArrivedSeq = arrSeq;
          document.getElementById("arrived_msg").textContent = d.delivery_arrived_msg || "Destination reached!";
          document.getElementById("arrived_modal").classList.add("open");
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
        document.getElementById("tag_age_s").textContent = fmt(d.tag_age_s, "s", 2);
        document.getElementById("fpv_hud").textContent = d.tag_fresh
          ? `TAG ${d.tag_id} | ${fmt(d.tag_bearing, " deg", 1)} | ${fmt(d.tag_distance, " cm", 0)}`
          : `TAG: NONE | YAW: ${fmt(d.yaw_deg, " deg", 1)}`;

        document.getElementById("left_cm").textContent = fmtSonar(d.left_cm);
        document.getElementById("center_cm").textContent = fmtSonar(d.center_cm);
        document.getElementById("right_cm").textContent = fmtSonar(d.right_cm);
        document.getElementById("telemetry_age_s").textContent = fmt(d.telemetry_age_s, "s", 2);

        const lt = d.left_ticks ?? "--", rt = d.right_ticks ?? "--";
        document.getElementById("ticks").textContent = `${lt} / ${rt}`;
        const lr = d.left_rpm !== null && d.left_rpm !== undefined ? Number(d.left_rpm).toFixed(1) : "--";
        const rr = d.right_rpm !== null && d.right_rpm !== undefined ? Number(d.right_rpm).toFixed(1) : "--";
        document.getElementById("rpm").textContent = `${lr} / ${rr}`;
        document.getElementById("mcu_seen").textContent = d.mcu_seen ? "ONLINE" : "WAITING";
        document.getElementById("camera_age_s").textContent = fmt(d.camera_age_s, "s", 2);
        document.getElementById("last_event").textContent = d.last_event || "--";
      } catch (e) {
        setPill("pill-cam", "DISCONNECTED", "bad");
      } finally {
        clearTimeout(timer);
        setTimeout(poll, 450);
      }
    }
    poll();
  </script>
</body>
</html>
"""


def start_order_transit():
    with order_mgr.lock:
        ord_now = order_mgr.get_active()
        if not ord_now or ord_now["phase"] != "PHARMACY_LOAD":
            return False, "Order is not awaiting pharmacy dispatch"
        dest_tag = int(ord_now["dest_tag"])
        path = hospital_map.find_path(0, dest_tag)
        if not path:
            return False, f"No recorded route from Tag 0 to Tag {dest_tag}"
        order_mgr.update(phase="TRANSIT", note=f"Delivering to {ord_now['dest_name']}")

    esp32_box.lock()
    delivery_abort.clear()
    with state_lock:
        state["lock_locked"] = True
        state["docked_tag0"] = False
        state["delivery_dest_tag"] = dest_tag
        state["delivery_path"] = path
        state["delivery_status"] = "STARTING"
        state["delivery_step"] = f"{ord_now['order_id']}: Tag 0 -> {ord_now['dest_name']}"
        state["mode"] = "DELIVERING"
    return True, "Dispatched"


def start_order_return():
    with order_mgr.lock:
        ord_now = order_mgr.get_active()
        if not ord_now or ord_now["phase"] not in ("OPEN_PICKUP", "AWAITING_PICKUP"):
            return False, "Order is not at pickup stage"
        dest_tag = int(ord_now["dest_tag"])
        ret_path = hospital_map.find_path(dest_tag, 0)
        if ret_path:
            order_mgr.update(phase="RETURNING", note=f"Returning from {ord_now['dest_name']} to Tag 0")
        else:
            order_mgr.finish("COMPLETED", f"Delivered to {ord_now['dest_name']} (no return route)")

    esp32_box.lock()
    if not ret_path:
        esp32_box.reset()
        with state_lock:
            state["lock_locked"] = True
            state["delivery_status"] = "ORDER_COMPLETED"
            state["delivery_step"] = "Completed (no return route to Tag 0)"
            state["mode"] = "MANUAL"
        return True, "Completed (no return route)"
    delivery_abort.clear()
    with state_lock:
        state["lock_locked"] = True
        state["delivery_dest_tag"] = 0
        state["delivery_path"] = ret_path
        state["delivery_status"] = "RETURNING_BASE"
        state["delivery_step"] = f"{ord_now['order_id']}: Returning to Tag 0"
        state["mode"] = "DELIVERING"
    return True, "Returning to Base"


def cancel_active_order(reason: str = "Cancelled by operator"):
    ord_now = order_mgr.get_active()
    if not ord_now:
        return
    delivery_abort.set()
    stop_all_motion()
    esp32_box.reset()
    order_mgr.finish("CANCELLED", reason)
    with state_lock:
        state["lock_locked"] = True
        state["delivery_status"] = "IDLE"
        state["delivery_step"] = ""
        state["active_target_tag_id"] = None
        state["mode"] = "MANUAL"
    set_nav_state("MANUAL_IDLE")


class StreamHandler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        try:
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.connection.settimeout(10.0)
        except OSError:
            pass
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
        try:
            self._do_post()
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:  # never let an API error kill the handler silently
            traceback.print_exc()
            try:
                self._send_json(500, {"ok": False, "error": str(exc)})
            except Exception:
                pass

    def _do_post(self):
        data = self._read_json()

        if self.path == "/api/manual":
            ok, msg = handle_manual_action(
                str(data.get("action", "stop")),
                int(data.get("speed", 150)),
                float(data.get("throttle", 0.0)),
                float(data.get("steer", 0.0)),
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
            if order_mgr.get_active() is not None:
                esp32_box.reset()
                order_mgr.finish("CANCELLED", "Aborted by emergency stop / mode change")
            with state_lock:
                recorder.cancel()
                state["record_phase"] = "IDLE"
                state["docked_tag0"] = False
                state["record_target_tag"] = None
                state["pending_save_edge"] = None
                state["mode"] = mode
                state["active_target_tag_id"] = TARGET_TAG_ID if mode == "TAG_FOLLOW" else None
                state["delivery_status"] = "IDLE"
                state["delivery_step"] = ""
            set_nav_state("MANUAL_IDLE" if mode == "MANUAL" else "WAITING_TAG")
            self._send_json(200, {"ok": True, "mode": mode})
            return

        if self.path == "/api/dock0":
            with state_lock:
                if state["mode"] != "MANUAL" or state["record_phase"] != "IDLE":
                    self._send_json(400, {"ok": False, "error": "Another operation is active"})
                    return
                if state["docked_tag0"]:
                    self._send_json(400, {"ok": False, "error": "Already docked at Tag 0"})
                    return
            recorder.cancel()
            delivery_abort.clear()
            stop_all_motion()
            with state_lock:
                state["pending_save_edge"] = None
                state["record_from_tag"] = 0
                state["record_target_tag"] = None
                state["record_note"] = ""
                state["active_target_tag_id"] = 0
                state["record_phase"] = "DOCKING_0"
                state["delivery_status"] = "IDLE"
                state["delivery_step"] = ""
                state["mode"] = "DOCKING_0"
            self._send_json(200, {"ok": True, "record_phase": "DOCKING_0"})
            return

        if self.path == "/api/record/config":
            with state_lock:
                state["auto_dock_next"] = bool(data.get("auto_dock_next", True))
            self._send_json(200, {"ok": True, "auto_dock_next": state["auto_dock_next"]})
            return

        if self.path == "/api/lock":
            lock = bool(data.get("lock", True))
            esp_ok, _ = esp32_box.lock() if lock else esp32_box.unlock()
            send("kL" if lock else "kU")
            with state_lock:
                state["lock_locked"] = lock
            self._send_json(200, {"ok": True, "lock_locked": lock, "esp32_ok": esp_ok})
            return

        if self.path == "/api/esp32/config":
            url = esp32_box.set_url(str(data.get("url", "")))
            ok, st = esp32_box.fetch_status()
            self._send_json(200 if ok else 502, {"ok": ok, "base_url": url, "status": st})
            return

        if self.path == "/api/nurses/register_tap":
            emp_id = str(data.get("emp_id", "")).strip()
            name = str(data.get("name", "")).strip()
            uid = str(data.get("nfc_uid", "")).strip().upper()
            if not uid:
                ok_st, st = esp32_box.fetch_status()
                if not ok_st:
                    self._send_json(502, {"ok": False, "error": "ESP32 bay is offline — cannot read tapped NFC card"})
                    return
                uid = str(st.get("last_uid") or "").strip().upper()
                age_ms = st.get("last_uid_age_ms", 999999)
                if not uid or age_ms > 25000:
                    self._send_json(400, {"ok": False, "error": "Tap NFC card on the rover ESP32 reader first, then click Register"})
                    return
            ok_reg, msg, nurse = nurse_registry.register(emp_id, name, uid)
            self._send_json(200 if ok_reg else 400, {"ok": ok_reg, "message": msg, "error": msg, "nurse": nurse})
            return

        if self.path == "/api/nurses/delete":
            removed = nurse_registry.delete(str(data.get("emp_id", "")))
            self._send_json(200, {"ok": removed})
            return

        if self.path == "/api/orders/create":
            emp_id = str(data.get("emp_id", "")).strip().upper()
            if not emp_id:
                self._send_json(400, {"ok": False, "error": "Employee ID is required"})
                return
            items = data.get("items") or []
            if not items:
                self._send_json(400, {"ok": False, "error": "Select at least one medicine item"})
                return
            if data.get("dest_tag") is None:
                self._send_json(400, {"ok": False, "error": "Delivery room is required"})
                return
            dest_tag = int(data.get("dest_tag"))
            if dest_tag == 0:
                self._send_json(400, {"ok": False, "error": "Select a patient room (not Tag 0)"})
                return
            if order_mgr.get_active() is not None:
                self._send_json(400, {"ok": False, "error": "An order is already in progress"})
                return
            s = snapshot()
            if s["mode"] != "MANUAL" or s["record_phase"] != "IDLE":
                self._send_json(400, {"ok": False, "error": "Rover is currently busy"})
                return
            path = hospital_map.find_path(0, dest_tag)
            if not path:
                self._send_json(400, {"ok": False, "error": f"No recorded route from Tag 0 to Tag {dest_tag}"})
                return
            nurse = nurse_registry.lookup(emp_id)
            nurse_name = nurse["name"] if nurse else f"Nurse {emp_id}"
            nfc_uid = nurse.get("nfc_uid", "") if nurse else ""
            dest_name = hospital_map.nodes.get(str(dest_tag), {}).get("name", f"Room {dest_tag}")
            delivery_abort.clear()
            stop_all_motion()
            created = order_mgr.create(emp_id, nurse_name, nfc_uid, dest_tag, dest_name, items)
            with state_lock:
                state["docked_tag0"] = False
                state["active_target_tag_id"] = 0
                state["delivery_status"] = "ORDER_DOCK_BASE"
                state["delivery_step"] = f"{created['order_id']}: Moving to Base (Tag 0)"
                state["mode"] = "ORDER_BASE_DOCK"
            self._send_json(
                200,
                {
                    "ok": True,
                    "order_id": created["order_id"],
                    "emp_id": created["emp_id"],
                    "dest_tag": dest_tag,
                    "dest_name": dest_name,
                    "pin": created["pin"],
                    "requires_nfc": bool(nfc_uid),
                },
            )
            return

        if self.path == "/api/orders/dispatch":
            ok, msg = start_order_transit()
            self._send_json(200 if ok else 400, {"ok": ok, "message": msg, "error": msg})
            return

        if self.path == "/api/orders/verify_pin":
            ok, msg = order_mgr.verify_pin(str(data.get("pin", "")))
            if not ok:
                self._send_json(400, {"ok": False, "error": msg})
                return
            esp_ok, _ = esp32_box.unlock()
            order_mgr.update(phase="OPEN_PICKUP", unlocked_by="PIN", note="Unlocked via Web PIN - collect items")
            with state_lock:
                state["lock_locked"] = False
                state["delivery_status"] = "BAY_UNLOCKED_PIN"
                state["delivery_step"] = "Unlocked via PIN — collect medicines"
            self._send_json(200, {"ok": True, "message": "Bay unlocked", "esp32_ok": esp_ok})
            return

        if self.path == "/api/orders/complete_pickup":
            ok, msg = start_order_return()
            self._send_json(200 if ok else 400, {"ok": ok, "message": msg, "error": msg})
            return

        if self.path == "/api/orders/cancel":
            cancel_active_order("Cancelled from dashboard")
            self._send_json(200, {"ok": True})
            return

        if self.path == "/api/record/start":
            s = snapshot()
            if s["mode"] != "MANUAL" or s["record_phase"] != "IDLE":
                self._send_json(400, {"ok": False, "error": "Busy with another operation"})
                return
            if not s["docked_tag0"]:
                self._send_json(400, {"ok": False, "error": "Click DOCK (TAG 0) first"})
                return
            from_tag = 0
            recorder.cancel()
            delivery_abort.clear()
            stop_all_motion()
            l_t, r_t = read_ticks(0.4)
            s2 = snapshot()
            start_yaw = s2["tag0_dock_yaw"] if s2["tag0_dock_yaw"] is not None else (
                float(s2["yaw_deg"]) if s2["yaw_deg"] is not None else 0.0
            )
            vis_from = s2.get("visible_tags", {}).get(0)
            if vis_from and (time.monotonic() - vis_from["time"] < 1.0) and s2["yaw_deg"] is not None:
                start_yaw = wrap_angle_180(float(s2["yaw_deg"]) - float(vis_from["bearing"]))
            recorder.start(from_tag, start_yaw, l_t, r_t)
            if "0" not in hospital_map.nodes:
                hospital_map.upsert_node(0, "Pharmacy Base", is_room=False, dock_yaw=start_yaw)
            with state_lock:
                state["pending_save_edge"] = None
                state["docked_tag0"] = False
                state["record_from_tag"] = from_tag
                state["record_target_tag"] = None
                state["record_note"] = ""
                state["active_target_tag_id"] = None
                state["record_phase"] = "RECORDING"
                state["record_started_at"] = time.monotonic()
                state["delivery_status"] = "IDLE"
                state["delivery_step"] = ""
                state["mode"] = "MANUAL"
            set_nav_state("MANUAL_IDLE")
            self._send_json(200, {"ok": True, "record_phase": "RECORDING", "from_tag": from_tag})
            return

        if self.path == "/api/record/stop":
            if not bool(data.get("save", False)):
                delivery_abort.set()
                stop_all_motion()
                recorder.cancel()
                with state_lock:
                    state["record_phase"] = "IDLE"
                    state["docked_tag0"] = False
                    state["record_target_tag"] = None
                    state["pending_save_edge"] = None
                    if state["mode"] in ("DOCKING_0", "RECORD_PREP", "RECORD_DOCKING"):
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
                stop_all_motion()
                time.sleep(0.15)
                l_t, r_t = read_ticks(0.4)
                s = snapshot()
                recorder.update(
                    l_t,
                    r_t,
                    s["yaw_deg"],
                    1 if recorder.active and not recorder.paused else 0,
                )
                end_yaw = float(s["yaw_deg"]) if s["yaw_deg"] is not None else 0.0
                if s["tag_time"] and (time.monotonic() - s["tag_time"] < 1.0) and s["tag_id"] == to_tag:
                    end_yaw = wrap_angle_180(end_yaw - float(s["tag_bearing"]))
                rec = recorder.finish(end_yaw)
            if rec is None:
                self._send_json(400, {"ok": False, "error": "Recorder was not active"})
                return
            hospital_map.upsert_node(to_tag, name, is_room=is_room, dock_yaw=rec["end_yaw"])
            hospital_map.upsert_edge(
                rec["from_tag"],
                to_tag,
                rec["start_yaw"],
                rec["end_yaw"],
                rec["segments"],
                create_reverse=True,
                spot_yaw=rec.get("spot_yaw"),
            )
            with state_lock:
                state["last_known_tag_id"] = to_tag
                state["docked_tag0"] = False
                state["record_phase"] = "IDLE"
                state["record_target_tag"] = None
                state["pending_save_edge"] = None
                state["active_target_tag_id"] = None
                state["record_note"] = f"Saved {name} (Tag {to_tag})"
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
            if s["mode"] != "MANUAL" or s["record_phase"] != "IDLE":
                self._send_json(400, {"ok": False, "error": "Finish or cancel current dock/record first"})
                return
            now = time.monotonic()
            vis_fresh = [
                v for v in s.get("visible_tags", {}).values() if (now - v["time"] < 1.5)
            ]
            if any(int(v["id"]) == 0 for v in vis_fresh) and dest_tag != 0:
                start_tag = 0
            elif vis_fresh:
                start_tag = int(min(vis_fresh, key=lambda v: v["distance"])["id"])
            elif s["last_known_tag_id"] is not None and dest_tag == 0:
                start_tag = int(s["last_known_tag_id"])
            else:
                start_tag = 0
            path = hospital_map.find_path(start_tag, dest_tag)
            if path is None:
                self._send_json(
                    400,
                    {"ok": False, "error": f"No recorded route from Tag {start_tag} to Tag {dest_tag}"},
                )
                return
            if not path:
                self._send_json(400, {"ok": False, "error": f"Already at Tag {dest_tag}"})
                return
            delivery_abort.clear()
            with state_lock:
                state["docked_tag0"] = False
                state["delivery_dest_tag"] = dest_tag
                state["delivery_path"] = path
                state["delivery_status"] = "STARTING"
                state["delivery_step"] = f"Tag {start_tag} -> Tag {dest_tag}"
                state["mode"] = "DELIVERING"
            self._send_json(200, {"ok": True, "start_tag": start_tag, "dest_tag": dest_tag, "legs": len(path)})
            return

        self.send_error(404)

    def do_GET(self):
        global last_nurse_ping
        parsed = urlsplit(self.path)
        req_path = parsed.path
        qs = parse_qs(parsed.query)

        if req_path == "/":
            body = DASHBOARD_HTML.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if req_path == "/nurse":
            last_nurse_ping = time.monotonic()
            body = NURSE_HTML.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if req_path == "/api/catalog":
            q = qs.get("q", [""])[0]
            self._send_json(200, {"ok": True, "items": med_catalog.search(q)})
            return
        if req_path == "/api/nurses":
            last_nurse_ping = time.monotonic()
            emp = qs.get("emp_id", [""])[0]
            if emp:
                self._send_json(200, {"ok": True, "nurse": nurse_registry.lookup(emp)})
            else:
                self._send_json(200, {"ok": True, "nurses": nurse_registry.list_all()})
            return
        if req_path == "/status":
            try:
                self._send_json(200, status_payload())
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception:
                traceback.print_exc()
            return
        if req_path != "/video":
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Age", "0")
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Pragma", "no-cache")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            last_sent_seq = -1
            while not camera_stop.is_set():
                with frame_cond:
                    if frame_seq == last_sent_seq:
                        frame_cond.wait(timeout=0.4)
                    data = latest_jpeg
                    cur_seq = frame_seq
                if data and cur_seq != last_sent_seq:
                    last_sent_seq = cur_seq
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(data)).encode()
                        + b"\r\n\r\n"
                        + data
                        + b"\r\n"
                    )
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
def set_nav_state(nav_state, target_yaw=None, target_dist=None):
    with state_lock:
        prev = state["nav_state"]
        state["nav_state"] = nav_state
        state["nav_target_yaw"] = target_yaw
        state["nav_target_distance"] = target_dist
    if prev != nav_state:
        print(f"NAV STATE: {nav_state}", flush=True)


def do_turn(
    direction,
    degrees,
    max_deg=MAX_HARD_TURN_DEG,
    abort_if_tag_lost=True,
    check_abort=True,
    watch_tag_id=None,
):
    """Command a firmware gyro turn and wait for its result.

    Waits for the tSTART acknowledgement first, so a late 'tDONE,CANCELLED' left over from a
    previous turn can never be mistaken for the result of this one.
    If watch_tag_id is set, stops immediately once that tag enters the frame cleanly.
    """
    degrees = max(1.0, min(float(degrees), float(max_deg), 179.0))
    clear_command_events()
    send(f"t{direction}{degrees:.1f}")
    deadline = time.monotonic() + 6.0
    seen_start = False
    last_tag_seen = time.monotonic()
    while time.monotonic() < deadline:
        if camera_stop.is_set() or (check_abort and delivery_abort.is_set()):
            send("x")
            return False
        s = snapshot()
        now = time.monotonic()
        if watch_tag_id is not None:
            w_vis = s.get("visible_tags", {}).get(int(watch_tag_id))
            if w_vis and (now - w_vis["time"] < 0.45) and w_vis.get("side_px", 0) >= 8:
                send("x")
                print(f"TURN: spotted Tag {watch_tag_id} mid-turn; stopping", flush=True)
                return True
        if s["tag_time"] and now - s["tag_time"] < 0.6:
            last_tag_seen = now
        if abort_if_tag_lost and now - last_tag_seen > TAG_LOST_STOP_S:
            send("x")
            print("NAV: target lost during turn; motors stopped", flush=True)
            return False
        try:
            line = command_events.get(timeout=0.08)
        except queue.Empty:
            continue
        if line.startswith("tERROR"):
            print("TURN ERROR:", line, flush=True)
            return False
        if line.startswith("tSTART"):
            seen_start = True
            continue
        if seen_start and line.startswith("tDONE"):
            print("TURN RESULT:", line, flush=True)
            return line.startswith("tDONE,TARGET_REACHED")
    send("x")
    print("NAV: turn timed out", flush=True)
    return False


def turn_to_yaw(target_yaw, tol=4.0, tries=4, watch_tag_id=None):
    """Closed-loop pivot to an absolute IMU yaw (splits big turns, retries after short/IMU-stale turns)."""
    for _ in range(tries):
        if aborted():
            return False
        s = snapshot()
        if watch_tag_id is not None:
            w_vis = s.get("visible_tags", {}).get(int(watch_tag_id))
            if w_vis and (time.monotonic() - w_vis["time"] < TAG_FRESH_S):
                return True
        cur = s["yaw_deg"]
        if cur is None:
            return False
        diff = wrap_angle_180(target_yaw - float(cur))
        if abs(diff) <= tol:
            return True
        direction = "L" if diff > 0 else "R"
        do_turn(
            direction,
            min(abs(diff), MAX_TURN_CHUNK_DEG),
            max_deg=MAX_TURN_CHUNK_DEG,
            abort_if_tag_lost=False,
            watch_tag_id=watch_tag_id,
        )
        time.sleep(0.25)  # let yaw telemetry settle
    s = snapshot()
    if watch_tag_id is not None:
        w_vis = s.get("visible_tags", {}).get(int(watch_tag_id))
        if w_vis and (time.monotonic() - w_vis["time"] < TAG_FRESH_S):
            return True
    if s["yaw_deg"] is None:
        return False
    return abs(wrap_angle_180(target_yaw - float(s["yaw_deg"]))) <= tol * 2.0


def read_ticks(timeout=0.5):
    """Ask for fresh encoder ticks and wait until they arrive."""
    t0 = time.monotonic()
    send("e")
    while time.monotonic() - t0 < timeout:
        s = snapshot()
        if s["ticks_time"] > t0 and s["left_ticks"] is not None:
            return s["left_ticks"], s["right_ticks"]
        time.sleep(0.02)
    s = snapshot()
    return s["left_ticks"], s["right_ticks"]


def run_tag_homing_step(s, now, was_tracking, locked_target_yaw, locked_distance, allow_coast=True, avoid_obstacles=True):
    """Run one iteration of IMU-guided AprilTag homing. Returns (was_tracking, locked_target_yaw, locked_distance, arrived)."""
    tag_age = (now - s["tag_time"]) if s["tag_time"] else 999.0
    tag_fresh = tag_age < TAG_FRESH_S
    if allow_coast:
        coast_limit = TAG_CLOSE_COAST_S if (locked_distance is not None and locked_distance < STOP_DISTANCE_CM + 25.0) else TAG_COAST_S
    else:
        # Only ride out 1-2 dropped/blurred frames (~0.25 s); never drive blind if tag leaves frame
        coast_limit = 0.25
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
    # During continuous TAG_FOLLOW avoid obstacles; during dock_at_tag, let dock_at_tag stop/back up instead of swinging away from the tag.
    if avoid_obstacles and telemetry_fresh and center_cm is not None and center_cm <= OBSTACLE_STOP_CM:
        send("x")
        set_nav_state("OBSTACLE_TURN", locked_target_yaw, distance)
        left_cm = s["left_cm"] if s["left_cm"] is not None else 0
        right_cm = s["right_cm"] if s["right_cm"] is not None else 0
        avoid_dir = "L" if left_cm >= right_cm else "R"
        print(f"NAV: obstacle C={center_cm} L={left_cm} R={right_cm} -> turning {avoid_dir}", flush=True)
        send("c-150,-150")
        time.sleep(0.25)
        send("x")
        do_turn(avoid_dir, OBSTACLE_TURN_DEG, max_deg=MAX_HARD_TURN_DEG, abort_if_tag_lost=False)
        return False, locked_target_yaw, locked_distance, False

    if tag_fresh and abs(bearing) >= SHARP_TURN_DEG:
        send("x")
        set_nav_state("SHARP_TURN", locked_target_yaw, distance)
        direction = "R" if bearing > 0 else "L"
        step_deg = max(3.0, min(abs(bearing) * 0.75, 15.0))
        print(f"NAV: sharp turn {direction} {step_deg:.1f} deg (tag bearing={bearing:+.1f}, dist={distance:.0f})", flush=True)
        do_turn(direction, step_deg, max_deg=15.0, abort_if_tag_lost=False)
        return False, locked_target_yaw, locked_distance, False

    if s["imu_ready"] and locked_target_yaw is not None:
        set_nav_state("IMU_TRACKING" if tag_fresh else "IMU_COASTING", locked_target_yaw, distance)
        if tag_fresh or s["motion_state"] != 2:
            rem_cm = max(
                DRIVE_LEAD_CM + 1.5,
                min(MAX_DRIVE_STEP_CM, (distance - STOP_DISTANCE_CM) + DRIVE_LEAD_CM),
            )
            send_guided_drive(rem_cm, locked_target_yaw, s["motion_state"])
        return was_tracking, locked_target_yaw, locked_distance, False

    if tag_fresh:
        set_nav_state("PWM_TRACKING", None, distance)
        base_pwm = BASE_DRIVE_PWM if distance > 70.0 else MIN_DRIVE_PWM
        steer = max(-MAX_STEER_PWM, min(MAX_STEER_PWM, int(round(STEER_KP * bearing))))
        left_pwm = max(0, min(235, base_pwm + steer))
        right_pwm = max(0, min(235, base_pwm - steer))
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


def _sample_fresh_tag(target_tag_id: int, samples: int = 3, max_wait_s: float = 0.55):
    """Collect a few fresh detections after stopping to average out frame jitter."""
    dists, bearings = [], []
    last_t = 0.0
    deadline = time.monotonic() + max_wait_s
    while len(dists) < samples and time.monotonic() < deadline:
        s = snapshot()
        vis = s.get("visible_tags", {}).get(int(target_tag_id))
        if vis and vis["time"] > last_t and (time.monotonic() - vis["time"] < 0.35):
            last_t = vis["time"]
            dists.append(float(vis["distance"]))
            bearings.append(float(vis["bearing"]))
        time.sleep(0.05)
    if not dists:
        return None, None
    return sum(dists) / len(dists), sum(bearings) / len(bearings)


def _find_fresh_tag(target_tag_id: int, wait_s: float = 0.30):
    """Wait briefly while stationary to see if target_tag_id is freshly visible."""
    tid = int(target_tag_id)
    deadline = time.monotonic() + wait_s
    while time.monotonic() < deadline and not aborted():
        s = snapshot()
        now = time.monotonic()
        vis = s.get("visible_tags", {}).get(tid)
        if vis and (now - vis["time"] < TAG_FRESH_S):
            return vis
        time.sleep(0.05)
    return None


def scan_for_tag(
    target_tag_id: int,
    preferred_dir=None,
    search_mode: str = "oscillate",
    last_dist=None,
    back_up_if_close: bool = True,
):
    """Sweep left/right by nudging (like a servo pan) until target_tag_id enters view, then center it."""
    tid = int(target_tag_id)
    send("x")
    time.sleep(0.22)
    vis = _find_fresh_tag(tid, wait_s=0.28)
    if vis is not None:
        return vis

    s = snapshot()
    tele_fresh = s["telemetry_time"] and (time.monotonic() - s["telemetry_time"] < 0.8)
    if back_up_if_close and (
        (last_dist is not None and last_dist < 90.0)
        or (tele_fresh and s["center_cm"] is not None and s["center_cm"] <= 55)
    ):
        send("c-150,-150")
        time.sleep(0.28)
        send("x")
        time.sleep(0.20)
        vis = _find_fresh_tag(tid, wait_s=0.28)
        if vis is not None:
            return vis

    s = snapshot()
    scan_center_yaw = float(s["yaw_deg"]) if (s["imu_ready"] and s["yaw_deg"] is not None) else None
    pref = "L" if preferred_dir == "L" else "R"
    sign = 1.0 if pref == "L" else -1.0  # +yaw = Left, -yaw = Right

    if search_mode == "side_bias":
        raw_offsets = [12, 24, 38, 54, -15, 72, -32, 92, -52]
    else:
        raw_offsets = [12, -12, 24, -24, 38, -38, 55, -55, 75, -75]

    print(
        f"SCAN[{tid}]: mode={search_mode} pref={pref} center_yaw={scan_center_yaw}",
        flush=True,
    )

    if scan_center_yaw is not None:
        for off in raw_offsets:
            if aborted():
                send("x")
                return None
            goal_yaw = wrap_angle_180(scan_center_yaw + sign * off)
            turn_to_yaw(goal_yaw, tol=4.0, tries=2, watch_tag_id=tid)
            send("x")
            time.sleep(0.18)
            vis = _find_fresh_tag(tid, wait_s=0.32)
            if vis is not None:
                print(
                    f"SCAN[{tid}]: found at offset {sign * off:+.0f} deg "
                    f"(bearing={vis['bearing']:+.1f}, dist={vis['distance']:.0f})",
                    flush=True,
                )
                break
    else:
        # Fallback timed nudges when IMU yaw is unavailable
        rel_steps = (
            [(pref, 0.16), (pref, 0.16), (pref, 0.16), ("R" if pref == "L" else "L", 0.50)]
            if search_mode == "side_bias"
            else [
                (pref, 0.15),
                ("R" if pref == "L" else "L", 0.30),
                (pref, 0.45),
                ("R" if pref == "L" else "L", 0.60),
            ]
        )
        for d_dir, dur in rel_steps:
            if aborted():
                send("x")
                return None
            send(f"c-{MANUAL_TURN_PWM},{MANUAL_TURN_PWM}" if d_dir == "L" else f"c{MANUAL_TURN_PWM},-{MANUAL_TURN_PWM}")
            time.sleep(dur)
            send("x")
            time.sleep(0.18)
            vis = _find_fresh_tag(tid, wait_s=0.32)
            if vis is not None:
                break

    if vis is None:
        send("x")
        return None

    # Correct facing toward the newly acquired tag before resuming docking
    if abs(float(vis["bearing"])) > ALIGN_TOLERANCE_DEG and snapshot()["imu_ready"]:
        corr_dir = "R" if vis["bearing"] > 0 else "L"
        corr_deg = max(3.0, min(abs(float(vis["bearing"])) * 0.85, 15.0))
        do_turn(corr_dir, corr_deg, max_deg=15.0, abort_if_tag_lost=False)
        time.sleep(0.18)
        settled_vis = _find_fresh_tag(tid, wait_s=0.25)
        if settled_vis is not None:
            vis = settled_vis
    return vis


def dock_at_tag(target_tag_id: int, timeout_s: float = 40.0, preferred_dir=None) -> bool:
    """Autonomously dock with tag centered (|bearing| <= ALIGN_TOLERANCE_DEG) at STOP_DISTANCE_CM."""
    tid = int(target_tag_id)
    with state_lock:
        state["active_target_tag_id"] = tid
    was_t, lock_yaw, lock_dist = False, None, None
    init_vis = snapshot().get("visible_tags", {}).get(tid)
    if init_vis is not None:
        last_seen_bearing = float(init_vis["bearing"])
        last_seen_dist = float(init_vis["distance"])
    else:
        last_seen_bearing = -15.0 if preferred_dir == "L" else (15.0 if preferred_dir == "R" else 0.0)
        last_seen_dist = None
    settle_retries = 0
    miss_avg = 0
    lost_since = None
    deadline = time.monotonic() + timeout_s
    print(f"DOCK[{tid}]: start (seed_bearing={last_seen_bearing:+.1f})", flush=True)

    while time.monotonic() < deadline and not aborted():
        s = snapshot()
        now = time.monotonic()
        tele_fresh = s["telemetry_time"] and (now - s["telemetry_time"] < 0.8)
        if tele_fresh and s["center_cm"] is not None and s["center_cm"] <= 42:
            send("x")
            send("c-150,-150")
            time.sleep(0.22)
            send("x")
            time.sleep(0.15)
            was_t = False
            continue

        vis = s.get("visible_tags", {}).get(tid)
        fresh = bool(vis and (now - vis["time"] < TAG_FRESH_S))

        if fresh:
            lost_since = None
            dist = float(vis["distance"])
            bearing = float(vis["bearing"])
            last_seen_bearing = bearing
            last_seen_dist = dist

            # Stage 2: Precision center settle once at target distance
            if dist <= STOP_DISTANCE_CM + 2.0:
                send("x")
                time.sleep(0.20)
                avg_d, avg_b = _sample_fresh_tag(tid, samples=2, max_wait_s=0.45)
                if avg_d is None:
                    miss_avg += 1
                    if miss_avg < 2:
                        time.sleep(0.1)
                        continue
                    miss_avg = 0
                    set_nav_state("TAG_SEARCH_SCAN", lock_yaw, last_seen_dist)
                    found_vis = scan_for_tag(
                        tid,
                        preferred_dir="R" if last_seen_bearing >= 0 else "L",
                        search_mode="oscillate",
                        last_dist=last_seen_dist,
                        back_up_if_close=True,
                    )
                    if found_vis is None:
                        break
                    last_seen_bearing = float(found_vis["bearing"])
                    last_seen_dist = float(found_vis["distance"])
                    was_t = False
                    continue
                else:
                    miss_avg = 0

                if (
                    (abs(avg_d - STOP_DISTANCE_CM) <= DOCK_DIST_TOL_CM and abs(avg_b) <= ALIGN_TOLERANCE_DEG)
                    or (settle_retries >= 3 and abs(avg_d - STOP_DISTANCE_CM) <= 8.0 and abs(avg_b) <= 6.0)
                    or settle_retries >= 6
                ):
                    send("x")
                    set_nav_state("ARRIVED", lock_yaw, avg_d)
                    return True

                settle_retries += 1
                if avg_d < STOP_DISTANCE_CM - DOCK_DIST_TOL_CM:
                    send("c-150,-150")
                    time.sleep(0.24)
                    send("x")
                    time.sleep(0.15)
                elif abs(avg_b) > ALIGN_TOLERANCE_DEG:
                    if abs(avg_b) > 20.0:
                        # far off to the side: back up so tag stays in FOV while turning
                        send("c-150,-150")
                        time.sleep(0.26)
                        send("x")
                        time.sleep(0.12)
                    turn_dir = "R" if avg_b > 0 else "L"
                    do_turn(turn_dir, max(3.0, min(abs(avg_b) * 0.85, 15.0)), max_deg=15.0, abort_if_tag_lost=False)
                else:
                    yaw_now = float(s["yaw_deg"]) if s["yaw_deg"] is not None else 0.0
                    aim_y = wrap_angle_180(yaw_now - avg_b)
                    send(f"dG{DRIVE_LEAD_CM + 2.5:.1f},{aim_y:.2f}")
                    time.sleep(0.22)
                    send("x")
                    time.sleep(0.12)
                was_t = False
                continue

            # Stage 1: Keep tag aimed straight at center of frame (never steer off-tag)
            s["tag_id"] = tid
            s["tag_bearing"] = bearing
            s["tag_distance"] = dist
            s["tag_target_yaw"] = (
                wrap_angle_180(float(s["yaw_deg"]) - bearing)
                if s["yaw_deg"] is not None
                else vis["target_yaw"]
            )
            s["tag_time"] = vis["time"]
        else:
            if lost_since is None:
                lost_since = now
            if vis is not None:
                s["tag_id"] = tid
                s["tag_bearing"] = float(vis["bearing"])
                s["tag_distance"] = float(vis["distance"])
                s["tag_target_yaw"] = vis["target_yaw"]
                s["tag_time"] = vis["time"]

            # Out of sight: stop quickly and run left/right nudge sweep to reacquire tag
            if not was_t and (now - lost_since) > 0.35:
                send("x")
                set_nav_state("TAG_SEARCH_SCAN", lock_yaw, last_seen_dist)
                pref = "R" if last_seen_bearing >= 0 else "L"
                print(f"DOCK[{tid}]: lost tag -> nudge scan (pref={pref}, last_b={last_seen_bearing:+.1f})", flush=True)
                found_vis = scan_for_tag(
                    tid,
                    preferred_dir=pref,
                    search_mode="oscillate",
                    last_dist=last_seen_dist,
                    back_up_if_close=True,
                )
                if found_vis is None:
                    break
                last_seen_bearing = float(found_vis["bearing"])
                last_seen_dist = float(found_vis["distance"])
                lost_since = None
                was_t = False
                continue

        was_t, lock_yaw, lock_dist, arrived = run_tag_homing_step(
            s, now, was_t, lock_yaw, lock_dist, allow_coast=False, avoid_obstacles=False
        )
        if arrived:
            was_t = False
        time.sleep(0.08)

    send("x")
    return False


# ------------------------- DELIVERY (REPLAY) -------------------------
def delivery_fail(status, step):
    send("x")
    if delivery_abort.is_set():
        return  # user already took over
    print(f"DELIVERY FAILED: {status} - {step}", flush=True)
    if order_mgr.get_active() is not None:
        esp32_box.lock()
        order_mgr.finish("FAILED", step)
    with state_lock:
        state["delivery_status"] = status
        state["delivery_step"] = step
        state["mode"] = "MANUAL"
        state["active_target_tag_id"] = None
    set_nav_state("MANUAL_IDLE")


def wait_obstacle_clear(target_yaw, check_tag_id=None):
    """Stand still until center sonar clears (with hysteresis). Returns CLEAR, TAG_SPOTTED, ABORT, or TIMEOUT."""
    send("x")
    t0 = time.monotonic()
    while time.monotonic() - t0 < OBSTACLE_WAIT_TIMEOUT_S:
        if aborted():
            return "ABORT"
        s = snapshot()
        now = time.monotonic()
        if check_tag_id is not None:
            vis_to = s.get("visible_tags", {}).get(int(check_tag_id))
            if (
                vis_to
                and (now - vis_to["time"] < TAG_FRESH_S)
                and vis_to["distance"] <= EARLY_TAG_MAX_CM
                and (s.get("tag_streaks", {}).get(int(check_tag_id), 0) >= 2 or vis_to.get("side_px", 0) >= 10)
            ):
                return "TAG_SPOTTED"
        c = s["center_cm"]
        if c is None or c > REPLAY_OBSTACLE_STOP_CM + 10.0:
            return "CLEAR"
        with state_lock:
            state["delivery_status"] = "OBSTACLE_WAIT"
        set_nav_state("WAITING_OBSTACLE", target_yaw)
        time.sleep(0.2)
    return "TIMEOUT"


def replay_reverse(seg_cm, target_yaw):
    s = snapshot()
    cur = s["yaw_deg"]
    if cur is not None and abs(wrap_angle_180(target_yaw - float(cur))) >= PIVOT_THRESHOLD_DEG:
        set_nav_state("PATH_PIVOT", target_yaw)
        turn_to_yaw(target_yaw, tol=4.0)
    bl, br = read_ticks()
    best = 0.0
    last_prog = time.monotonic()
    deadline = time.monotonic() + max(15.0, seg_cm / 4.0 + 8.0)
    while True:
        if aborted():
            send("x")
            return "ABORT"
        now = time.monotonic()
        s = snapshot()
        traveled = _encoder_dist_cm(s["left_ticks"], s["right_ticks"], bl, br)
        if traveled >= seg_cm - 1.0:
            break
        if traveled > best + 0.5:
            best = traveled
            last_prog = now
        elif now - last_prog > SEG_NO_PROGRESS_S or now > deadline:
            send("x")
            return "STUCK"
        send("c-150,-150")
        time.sleep(0.15)
    send("x")
    return "DONE"


def drive_forward_until(seg_cm, target_yaw, check_tag_id=None, lead_cm=DRIVE_LEAD_CM):
    """Drive forward along target_yaw for seg_cm using encoder ticks and IMU."""
    bl, br = read_ticks()
    best = 0.0
    last_prog = time.monotonic()
    deadline = time.monotonic() + max(20.0, seg_cm / 4.0 + 12.0)

    while not aborted():
        s = snapshot()
        now = time.monotonic()

        if check_tag_id is not None:
            vis_to = s.get("visible_tags", {}).get(int(check_tag_id))
            if (
                vis_to
                and (now - vis_to["time"] < TAG_FRESH_S)
                and vis_to["distance"] <= EARLY_TAG_MAX_CM
                and (s.get("tag_streaks", {}).get(int(check_tag_id), 0) >= 2 or vis_to.get("side_px", 0) >= 10)
            ):
                return "TAG_SPOTTED", best

        tele_fresh = s["telemetry_time"] and (now - s["telemetry_time"] < 0.8)
        if tele_fresh and s["center_cm"] is not None and s["center_cm"] <= REPLAY_OBSTACLE_STOP_CM:
            obs_res = wait_obstacle_clear(target_yaw, check_tag_id=check_tag_id)
            if obs_res == "TAG_SPOTTED":
                return "TAG_SPOTTED", best
            if obs_res != "CLEAR":
                return ("ABORT" if obs_res == "ABORT" or aborted() else "OBSTACLE_TIMEOUT"), best
            last_prog = time.monotonic()
            continue

        traveled = _encoder_dist_cm(s["left_ticks"], s["right_ticks"], bl, br)
        if traveled >= seg_cm - 1.0:
            return "DONE", traveled

        if traveled > best + 0.5:
            best = traveled
            last_prog = now
        elif now - last_prog > SEG_NO_PROGRESS_S:
            send("x")
            return "STUCK", traveled

        if now > deadline:
            send("x")
            return "TIMEOUT", traveled

        with state_lock:
            state["delivery_status"] = "NAVIGATING_PATH"
        set_nav_state("PATH_DRIVE", target_yaw, round(seg_cm - traveled, 1))

        if s["imu_ready"]:
            rem_cmd = max(DRIVE_LEAD_CM + 2.0, min(MAX_DRIVE_STEP_CM, (seg_cm - traveled) + lead_cm))
            send_guided_drive(rem_cmd, target_yaw, s["motion_state"])
        else:
            send("c150,150")
        time.sleep(0.14)

    send("x")
    return "ABORT", best


def replay_edge(edge, yaw_offset, leg_idx, total_legs, is_final_leg):
    to_tag = edge["to_tag"]
    segments = simplify_segments(edge.get("segments", []))
    turn_side = edge.get("turn_side", "CENTER")
    early_tag_spotted = False

    for seg_idx, seg in enumerate(segments):
        if aborted():
            send("x")
            return "ABORT"

        seg_cm = float(seg.get("cm", 0.0))
        if seg_cm < 1.0:
            continue
        seg_dir = int(seg.get("dir", 1))
        target_yaw = wrap_angle_180(float(seg["yaw"]) - yaw_offset)

        s = snapshot()
        cur_yaw = float(s["yaw_deg"]) if s["yaw_deg"] is not None else target_yaw
        yaw_diff = wrap_angle_180(target_yaw - cur_yaw)

        if abs(yaw_diff) >= PIVOT_THRESHOLD_DEG:
            send("x")
            set_nav_state("PATH_PIVOT", target_yaw)
            turn_to_yaw(target_yaw, tol=4.0, watch_tag_id=to_tag)
            s_chk = snapshot()
            vis_chk = s_chk.get("visible_tags", {}).get(int(to_tag))
            if vis_chk and (time.monotonic() - vis_chk["time"] < TAG_FRESH_S):
                send("x")
                early_tag_spotted = True
                break

        if seg_dir < 0:
            set_nav_state(f"PATH_REV_{seg_idx + 1}", target_yaw, round(seg_cm, 1))
            res = replay_reverse(seg_cm, target_yaw)
            if res != "DONE":
                return res
            continue

        # Chain straight forward segments smoothly without braking if next segment is aligned
        lead_cm = DRIVE_LEAD_CM
        if seg_idx + 1 < len(segments):
            nxt = segments[seg_idx + 1]
            if int(nxt.get("dir", 1)) >= 0 and float(nxt.get("cm", 0.0)) >= 1.0:
                nxt_yaw = wrap_angle_180(float(nxt["yaw"]) - yaw_offset)
                if abs(wrap_angle_180(nxt_yaw - target_yaw)) < PIVOT_THRESHOLD_DEG:
                    lead_cm = CHAIN_LEAD_CM

        # Check for target tag entering the frame on EVERY segment so we stop immediately and dock
        set_nav_state(f"PATH_SEG_{seg_idx + 1}", target_yaw, round(seg_cm, 1))
        res, _ = drive_forward_until(seg_cm, target_yaw, check_tag_id=to_tag, lead_cm=lead_cm)

        if res == "TAG_SPOTTED":
            send("x")
            early_tag_spotted = True
            break
        if res == "OBSTACLE_TIMEOUT" and seg_idx == len(segments) - 1 and turn_side in ("L", "R"):
            print(
                f"REPLAY: corner/wall ahead on last segment before {turn_side} turn; advancing to turn & search",
                flush=True,
            )
            send("x")
            break
        if res != "DONE":
            send("x")
            return res
        if lead_cm == DRIVE_LEAD_CM:
            send("x")

    if not early_tag_spotted:
        send("x")
    return "TAG_SPOTTED" if early_tag_spotted else "DONE"


def execute_delivery():
    s = snapshot()
    path = list(s["delivery_path"])
    dest_tag = s["delivery_dest_tag"]
    dest_node = hospital_map.nodes.get(str(dest_tag), {})
    dest_name = dest_node.get("name", f"Tag {dest_tag}")

    # Step 0: Always dock onto starting tag (Tag 0) first to adjust position/yaw drift
    if path:
        start_tag = path[0]["from_tag"]
        with state_lock:
            state["delivery_status"] = f"PRE_DOCKING_TAG_{start_tag}"
            state["delivery_step"] = f"Docking at Tag {start_tag} to adjust drift"
        docked_start = dock_at_tag(start_tag, timeout_s=35.0)
        if not docked_start:
            delivery_fail(
                f"FAILED_DOCK_TAG_{start_tag}",
                f"Could not dock onto start Tag {start_tag}; keep Tag {start_tag} in frame and retry",
            )
            return
        time.sleep(0.20)

    yaw_offset = None
    total_legs = len(path)

    for leg_idx, edge in enumerate(path):
        if aborted():
            send("x")
            return

        from_tag = edge["from_tag"]
        to_tag = edge["to_tag"]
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
        if vis_from and (now - vis_from["time"] < 1.2):
            facing = wrap_angle_180(cur_yaw - vis_from["bearing"])
            yaw_offset = wrap_angle_180(expected_dock_yaw - facing)
        elif yaw_offset is None:
            yaw_offset = wrap_angle_180(expected_dock_yaw - cur_yaw)

        res = replay_edge(edge, yaw_offset, leg_idx, total_legs, leg_idx == total_legs - 1)
        if res == "ABORT" or aborted():
            send("x")
            return
        if res in ("STUCK", "TIMEOUT", "OBSTACLE_TIMEOUT"):
            delivery_fail(res, f"Leg {leg_idx + 1}/{total_legs} halted ({res}) before Tag {to_tag}")
            return

        # Turn toward learned spot facing angle if tag is not yet visible
        spot_target = float(edge.get("spot_yaw", edge.get("end_yaw", edge["start_yaw"])))
        turn_side = edge.get("turn_side")
        if turn_side not in ("L", "R", "CENTER"):
            net_turn = wrap_angle_180(spot_target - expected_dock_yaw)
            turn_side = "L" if net_turn > 8.0 else ("R" if net_turn < -8.0 else "CENTER")

        s = snapshot()
        vis_to = s.get("visible_tags", {}).get(to_tag)
        if not (vis_to and (time.monotonic() - vis_to["time"] < TAG_FRESH_S)):
            face_yaw = wrap_angle_180(spot_target - yaw_offset)
            set_nav_state("FACE_TAG", face_yaw)
            turn_to_yaw(face_yaw, tol=6.0, watch_tag_id=to_tag)
            time.sleep(0.22)

        # If still not visible, search toward the learned turn side via left/right nudges
        s = snapshot()
        vis_to = s.get("visible_tags", {}).get(to_tag)
        if not (vis_to and (time.monotonic() - vis_to["time"] < TAG_FRESH_S)):
            set_nav_state("TAG_SIDE_SEARCH")
            with state_lock:
                state["delivery_status"] = f"SEARCH_TAG_{to_tag}"
                state["delivery_step"] = (
                    f"Leg {leg_idx + 1}/{total_legs}: Nudge-searching {turn_side} side for Tag {to_tag}"
                )
            pref = turn_side if turn_side in ("L", "R") else None
            scan_for_tag(
                to_tag,
                preferred_dir=pref,
                search_mode="side_bias" if pref else "oscillate",
                last_dist=None,
                back_up_if_close=False,
            )

        # Final visual homing onto to_tag
        with state_lock:
            state["delivery_status"] = f"HOMING_TAG_{to_tag}"
            state["delivery_step"] = f"Leg {leg_idx + 1}/{total_legs}: Docking at {to_name}"

        docked_end = dock_at_tag(
            to_tag,
            timeout_s=45.0,
            preferred_dir=turn_side if turn_side in ("L", "R") else None,
        )
        if not docked_end:
            delivery_fail(
                f"FAILED_DOCK_TAG_{to_tag}",
                f"Could not find/dock at Tag {to_tag}",
            )
            return
        with state_lock:
            state["last_known_tag_id"] = to_tag

    # Completed all legs
    send("x")
    cur_order = order_mgr.get_active()
    if cur_order is not None:
        if cur_order["phase"] == "TRANSIT" and dest_tag != 0:
            esp32_box.arrived()
            order_mgr.update(
                phase="AWAITING_PICKUP",
                note=f"Arrived at {dest_name} — tap NFC badge or enter PIN",
            )
            with state_lock:
                state["lock_locked"] = True
                state["delivery_status"] = f"ARRIVED: {dest_name}"
                state["delivery_step"] = f"{cur_order['order_id']}: Tap NFC or enter PIN on /nurse"
                state["delivery_arrived_seq"] = int(state["delivery_arrived_seq"]) + 1
                state["delivery_arrived_msg"] = f"Reached {dest_name} for {cur_order['emp_id']}. Tap NFC or enter PIN on /nurse."
                state["docked_tag0"] = False
                state["mode"] = "MANUAL"
                state["active_target_tag_id"] = None
            set_nav_state("ARRIVED")
            return
        if cur_order["phase"] == "RETURNING":
            esp32_box.reset()
            order_mgr.finish("COMPLETED", f"Delivered to {cur_order['dest_name']} and returned to Base")
            with state_lock:
                state["lock_locked"] = True
                state["delivery_status"] = "ORDER_COMPLETED"
                state["delivery_step"] = "Back at Pharmacy Base (Tag 0)"
                state["docked_tag0"] = True
                state["mode"] = "MANUAL"
                state["active_target_tag_id"] = None
            set_nav_state("ARRIVED")
            return

    if dest_node.get("is_room", False) and dest_tag != 0:
        send("kU")
        esp32_box.unlock()
        with state_lock:
            state["lock_locked"] = False
    with state_lock:
        state["delivery_status"] = f"ARRIVED: {dest_name}"
        state["delivery_step"] = "Ready for medicine pickup" if dest_tag != 0 else "Back at Pharmacy Base"
        state["delivery_arrived_seq"] = int(state["delivery_arrived_seq"]) + 1
        state["delivery_arrived_msg"] = f"Reached {dest_name} (Tag {dest_tag})!"
        state["docked_tag0"] = False
        state["mode"] = "MANUAL"
        state["active_target_tag_id"] = None
    set_nav_state("ARRIVED")


def nav_failsafe(where, exc):
    traceback.print_exc()
    print(f"NAV FAILSAFE ({where}): {exc}", flush=True)
    delivery_abort.set()
    recorder.cancel()
    try:
        send("x")
    except Exception:
        pass
    with state_lock:
        state["mode"] = "MANUAL"
        state["record_phase"] = "IDLE"
        state["record_target_tag"] = None
        state["pending_save_edge"] = None
        state["active_target_tag_id"] = None
        state["delivery_status"] = f"FAILSAFE:{where}"
        state["delivery_step"] = str(exc)
    set_nav_state("MANUAL_IDLE")


def navigation_worker():
    print("NAV: ready (starting in MANUAL mode; use web UI to drive, record, or deliver)", flush=True)
    last_stop_sent = 0.0
    was_tracking = False
    locked_target_yaw = None
    locked_distance = None

    while not camera_stop.is_set():
        try:
            s = snapshot()
            now = time.monotonic()
            mode = s["mode"]

            if mode == "DELIVERING":
                try:
                    execute_delivery()
                except Exception as exc:
                    traceback.print_exc()
                    print(f"DELIVERY ERROR: {exc}", flush=True)
                    send("x")
                    with state_lock:
                        state["mode"] = "MANUAL"
                        state["active_target_tag_id"] = None
                        state["delivery_status"] = f"ERROR: {exc}"
                    set_nav_state("MANUAL_IDLE")
                was_tracking = False
                locked_target_yaw = None
                locked_distance = None
                time.sleep(0.1)
                continue

            if mode == "ORDER_BASE_DOCK":
                docked = False
                try:
                    docked = dock_at_tag(0, timeout_s=35.0)
                except Exception as exc:
                    traceback.print_exc()
                    print(f"ORDER_BASE_DOCK ERROR: {exc}", flush=True)
                if aborted() or snapshot()["mode"] != "ORDER_BASE_DOCK":
                    with state_lock:
                        state["active_target_tag_id"] = None
                        state["mode"] = "MANUAL"
                    set_nav_state("MANUAL_IDLE")
                    time.sleep(0.1)
                    continue
                ord_now = order_mgr.get_active()
                if not docked or ord_now is None:
                    send("x")
                    if ord_now is not None:
                        order_mgr.finish("FAILED", "Could not dock at Base (Tag 0)")
                    esp32_box.reset()
                    with state_lock:
                        state["active_target_tag_id"] = None
                        state["delivery_status"] = "ORDER_BASE_FAILED"
                        state["delivery_step"] = "Could not dock at Tag 0; keep Tag 0 in frame"
                        state["mode"] = "MANUAL"
                    set_nav_state("MANUAL_IDLE")
                    time.sleep(0.1)
                    continue
                ok_arm, _ = esp32_box.arm(ord_now["emp_id"], ord_now["nfc_uid"], ord_now["dest_name"])
                order_mgr.update(
                    phase="PHARMACY_LOAD",
                    load_started_at=time.monotonic(),
                    note=(
                        f"Bay unlocked at Base — load items for {ord_now['dest_name']} & click LOCK & DISPATCH"
                        if ok_arm
                        else "Docked at Base (ESP32 offline — check Wi-Fi/URL, then LOCK & DISPATCH)"
                    ),
                )
                with state_lock:
                    state["docked_tag0"] = True
                    state["last_known_tag_id"] = 0
                    state["lock_locked"] = False
                    state["delivery_status"] = "PHARMACY_LOAD"
                    state["delivery_step"] = f"{ord_now['order_id']}: Load items & click LOCK & DISPATCH"
                    state["active_target_tag_id"] = None
                    state["mode"] = "MANUAL"
                set_nav_state("ARRIVED")
                time.sleep(0.1)
                continue

            if mode == "DOCKING_0":
                docked = False
                try:
                    docked = dock_at_tag(0, timeout_s=35.0)
                except Exception as exc:
                    traceback.print_exc()
                    print(f"DOCKING_0 ERROR: {exc}", flush=True)
                if aborted() or snapshot()["mode"] != "DOCKING_0":
                    with state_lock:
                        state["docked_tag0"] = False
                        state["record_phase"] = "IDLE"
                        state["active_target_tag_id"] = None
                        state["mode"] = "MANUAL"
                    set_nav_state("MANUAL_IDLE")
                    time.sleep(0.1)
                    continue
                if not docked:
                    send("x")
                    with state_lock:
                        state["docked_tag0"] = False
                        state["record_phase"] = "IDLE"
                        state["active_target_tag_id"] = None
                        state["mode"] = "MANUAL"
                        state["record_note"] = "Could not dock Tag 0 — place Tag 0 in frame and retry"
                    set_nav_state("MANUAL_IDLE")
                    time.sleep(0.1)
                    continue
                s2 = snapshot()
                dock_yaw = float(s2["yaw_deg"]) if s2["yaw_deg"] is not None else 0.0
                vis0 = s2.get("visible_tags", {}).get(0)
                if vis0 and (time.monotonic() - vis0["time"] < 1.2) and s2["yaw_deg"] is not None:
                    dock_yaw = wrap_angle_180(dock_yaw - float(vis0["bearing"]))
                if "0" not in hospital_map.nodes:
                    hospital_map.upsert_node(0, "Pharmacy Base", is_room=False, dock_yaw=dock_yaw)
                with state_lock:
                    state["docked_tag0"] = True
                    state["tag0_dock_yaw"] = dock_yaw
                    state["last_known_tag_id"] = 0
                    state["record_phase"] = "IDLE"
                    state["record_note"] = ""
                    state["active_target_tag_id"] = None
                    state["mode"] = "MANUAL"
                set_nav_state("ARRIVED", dock_yaw, STOP_DISTANCE_CM)
                time.sleep(0.1)
                continue

            if mode == "RECORD_DOCKING":
                target_tid = s["record_target_tag"]
                docked = False
                try:
                    if target_tid is not None:
                        docked = dock_at_tag(int(target_tid), timeout_s=35.0)
                except Exception as exc:
                    traceback.print_exc()
                    print(f"RECORD_DOCKING ERROR: {exc}", flush=True)
                if aborted() or snapshot()["mode"] != "RECORD_DOCKING":
                    recorder.cancel()
                    with state_lock:
                        state["record_phase"] = "IDLE"
                        state["active_target_tag_id"] = None
                        state["mode"] = "MANUAL"
                    set_nav_state("MANUAL_IDLE")
                    time.sleep(0.1)
                    continue
                l_t, r_t = read_ticks(0.4)
                s2 = snapshot()
                end_yaw = float(s2["yaw_deg"]) if s2["yaw_deg"] is not None else 0.0
                vis_to = s2.get("visible_tags", {}).get(target_tid)
                if vis_to and (time.monotonic() - vis_to["time"] < 1.0):
                    end_yaw = wrap_angle_180(end_yaw - float(vis_to["bearing"]))
                finished = recorder.finish(end_yaw)
                with state_lock:
                    state["pending_save_edge"] = finished
                    state["record_phase"] = "READY_TO_SAVE"
                    state["record_note"] = "" if docked else f"STOPPED NEAR TAG {target_tid} — READY TO SAVE"
                    state["active_target_tag_id"] = None
                    state["mode"] = "MANUAL"
                set_nav_state("ARRIVED" if docked else "MANUAL_IDLE")
                time.sleep(0.1)
                continue

            if mode == "MANUAL":
                if delivery_abort.is_set():
                    delivery_abort.clear()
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
                        manual_ctrl["last_pwm"] = (0, 0)
                        send("x")
                        set_nav_state("MANUAL_IDLE")

                # Auto-dock when a new tag enters frame during Record Mode
                if (
                    s["record_phase"] == "RECORDING"
                    and s["auto_dock_next"]
                    and recorder.active
                    and (recorder.total_cm >= 10.0 or (now - s["record_started_at"]) >= 1.0)
                ):
                    candidates = [
                        (tid, vis)
                        for tid, vis in s.get("visible_tags", {}).items()
                        if tid != recorder.from_tag
                        and (now - vis["time"] < TAG_FRESH_S)
                        and vis["distance"] <= EARLY_TAG_MAX_CM
                        and (s["tag_streaks"].get(tid, 0) >= 2 or vis.get("side_px", 0) >= 10)
                    ]
                    if candidates:
                        tid, vis = min(candidates, key=lambda item: item[1]["distance"])
                        stop_all_motion()
                        spot_yaw = (
                            wrap_angle_180(float(s["yaw_deg"]) - float(vis["bearing"]))
                            if s["yaw_deg"] is not None
                            else None
                        )
                        recorder.pause(spot_yaw=spot_yaw)
                        time.sleep(0.20)  # allow braking & camera frame blur to settle before docking
                        with state_lock:
                            state["record_target_tag"] = tid
                            state["active_target_tag_id"] = tid
                            state["record_phase"] = "AUTO_DOCKING"
                            state["mode"] = "RECORD_DOCKING"
                        print(
                            f"RECORDER: spotted Tag {tid} ({vis['distance']:.0f} cm); locking manual & auto-docking",
                            flush=True,
                        )

                time.sleep(0.08)
                continue

            # TAG_FOLLOW mode (classic continuous Tag 0 tracking)
            if delivery_abort.is_set():
                delivery_abort.clear()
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
        except Exception as exc:
            nav_failsafe("NAV_WORKER", exc)
            time.sleep(0.5)


def monitor_worker():
    last_print = 0.0
    last_encoder_poll = 0.0
    watchdog_synced = False
    while not camera_stop.is_set():
        try:
            now = time.monotonic()
            with state_lock:
                mode_now = state["mode"]
                rec_on = recorder.active
                seen = state["mcu_seen"]
            if seen and not watchdog_synced:
                send("h1000")
                send("w1000")
                watchdog_synced = True
            # Never poll encoders during docking; keep Bridge free for motion commands
            if mode_now not in ("DOCKING_0", "ORDER_BASE_DOCK", "RECORD_PREP", "RECORD_DOCKING"):
                poll_interval = 0.25 if rec_on else (0.6 if mode_now == "DELIVERING" else 2.0)
                if now - last_encoder_poll >= poll_interval:
                    try:
                        send("e")
                    except Exception:
                        pass
                    last_encoder_poll = now
            if CONSOLE_DIAGNOSTICS and now - last_print >= STATUS_PRINT_INTERVAL_S:
                print_diagnostics()
                last_print = now
            time.sleep(0.15)
        except Exception as exc:
            traceback.print_exc()
            print(f"MONITOR ERROR: {exc}", flush=True)
            time.sleep(0.5)


def order_worker():
    """Poll the ESP32 smart medicine bay only during active orders, nurse portal use, or initial boot."""
    last_poll = 0.0
    boot_probed = False
    while not camera_stop.is_set():
        try:
            now = time.monotonic()
            ord_now = order_mgr.get_active()
            active_box_phase = ord_now and ord_now["phase"] in ("PHARMACY_LOAD", "AWAITING_PICKUP", "OPEN_PICKUP")
            nurse_recent = (now - last_nurse_ping) < 20.0
            if not boot_probed:
                boot_probed = True
                esp32_box.fetch_status()
                last_poll = now
                time.sleep(0.25)
                continue
            if not active_box_phase and not nurse_recent:
                time.sleep(0.4)
                continue
            interval = 0.6 if active_box_phase else 1.5
            if now - last_poll < interval:
                time.sleep(0.2)
                continue
            last_poll = now
            ok, esp = esp32_box.fetch_status()
            if not ok or not ord_now:
                continue

            esp_state = esp.get("state", "")
            phase = ord_now["phase"]

            if phase == "PHARMACY_LOAD":
                # Physical push button on ESP32 puts it into EN_ROUTE
                if esp_state == "EN_ROUTE":
                    print(f"ORDER {ord_now['order_id']}: ESP32 button locked bay -> dispatching", flush=True)
                    start_order_transit()
                elif ord_now.get("load_started_at") and (now - ord_now["load_started_at"]) > 300.0:
                    print(f"ORDER {ord_now['order_id']}: pharmacy load timed out", flush=True)
                    cancel_active_order("Pharmacy loading timed out (5 min)")

            elif phase == "AWAITING_PICKUP":
                if esp_state == "OPEN_PICKUP":
                    method = esp.get("unlocked_by") or "NFC"
                    order_mgr.update(
                        phase="OPEN_PICKUP",
                        unlocked_by=method,
                        note=f"Unlocked ({method}) — collect items",
                    )
                    with state_lock:
                        state["lock_locked"] = False
                        state["delivery_status"] = f"BAY_UNLOCKED_{method}"
                        state["delivery_step"] = f"Unlocked via {method} — collect items"
                elif esp_state == "PICKED_UP" or esp.get("pickup_done"):
                    start_order_return()

            elif phase == "OPEN_PICKUP":
                if esp_state == "PICKED_UP" or esp.get("pickup_done"):
                    print(f"ORDER {ord_now['order_id']}: pickup completed -> returning to Tag 0", flush=True)
                    start_order_return()
        except Exception as exc:
            traceback.print_exc()
            print(f"ORDER WORKER ERROR: {exc}", flush=True)
            time.sleep(0.5)


def start_app_once():
    global app_started
    with app_start_lock:
        if app_started:
            return
        app_started = True
    print("ROVER APP: starting Hospital Delivery + AprilTag Navigation", flush=True)
    try:
        send("h1000")
        send("w1000")
        send("x")
    except Exception as exc:
        print("MCU command startup warning:", exc, flush=True)
    threading.Thread(target=camera_worker, daemon=True, name="camera").start()
    threading.Thread(target=stream_server_worker, daemon=True, name="camera-stream").start()
    threading.Thread(target=monitor_worker, daemon=True, name="monitor").start()
    threading.Thread(target=navigation_worker, daemon=True, name="navigation").start()
    threading.Thread(target=order_worker, daemon=True, name="order-esp32").start()


def loop():
    start_app_once()
    time.sleep(0.2)


App.run(user_loop=loop)
