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
CAMERA_INDEX = "/dev/video2"
FRAME_W, FRAME_H = 640, 480
CAMERA_HFOV_DEG = 65.0
TAG_SIZE_CM = 15.0
TARGET_TAG_ID = 0
STOP_DISTANCE_CM = 30.0
AIM_TOLERANCE_DEG = 3.0
MAX_DRIVE_STEP_CM = 60.0
MAX_TURN_STEP_DEG = 12.0
MAX_HARD_TURN_DEG = 45.0
SHARP_TURN_DEG = 25.0
BASE_DRIVE_PWM = 155
MIN_DRIVE_PWM = 125
STEER_KP = 3.2
MAX_STEER_PWM = 95
OBSTACLE_STOP_CM = 35.0
OBSTACLE_TURN_DEG = 30.0
TAG_LOST_STOP_S = 1.0
CAMERA_PORT = 8080
STATUS_PRINT_INTERVAL_S = 2.0

# ------------------------- SHARED STATE -------------------------
state_lock = threading.RLock()
command_events = queue.Queue()
state = {
    "mcu_seen": False,
    "imu_ready": False,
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
    "tag_time": 0.0,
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
            elif parts[0] == "o" and len(parts) >= 7:
                state["distance_cm"] = float(parts[1])
                state["yaw_deg"] = float(parts[2])
                state["left_cm"] = int(float(parts[3]))
                state["center_cm"] = int(float(parts[4]))
                state["right_cm"] = int(float(parts[5]))
                state["motion_state"] = int(parts[6])
                state["telemetry_time"] = now
            elif parts[0] == "e" and len(parts) >= 3:
                state["left_ticks"] = int(parts[1])
                state["right_ticks"] = int(parts[2])
            elif parts[0] == "w" and len(parts) >= 3:
                state["left_rpm"] = float(parts[1])
                state["right_rpm"] = float(parts[2])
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
                    state["tag_id"] = int(marker_id)
                    state["tag_bearing"] = bearing
                    state["tag_distance"] = distance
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


# ------------------------- HTTP MJPEG VIEWER -------------------------
class StreamHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/status":
            body = json.dumps(snapshot(), default=str).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path not in ("/", "/video"):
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
        print(f"CAMERA STREAM: http://127.0.0.1:{CAMERA_PORT}/video", flush=True)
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


def navigation_worker():
    print("NAV: waiting for AprilTag; motors remain stopped until target is visible", flush=True)
    last_stop_sent = 0.0
    while not camera_stop.is_set():
        s = snapshot()
        now = time.monotonic()

        # Never move or turn when target tag is not visible
        tag_fresh = s["tag_time"] and (now - s["tag_time"] < 0.45)
        if not tag_fresh:
            if now - last_stop_sent > 0.5:
                send("x")
                last_stop_sent = now
            time.sleep(0.08)
            continue

        bearing = float(s["tag_bearing"])
        distance = float(s["tag_distance"])

        if distance <= STOP_DISTANCE_CM:
            send("x")
            print(f"NAV: arrived; estimated distance {distance:.1f} cm", flush=True)
            time.sleep(0.5)
            continue

        # Check for close front obstacle while tracking the tag
        telemetry_fresh = s["telemetry_time"] and (now - s["telemetry_time"] < 0.8)
        center_cm = s["center_cm"]
        if telemetry_fresh and center_cm is not None and center_cm <= OBSTACLE_STOP_CM:
            send("x")
            left_cm = s["left_cm"] if s["left_cm"] is not None else 0
            right_cm = s["right_cm"] if s["right_cm"] is not None else 0
            avoid_dir = "L" if left_cm >= right_cm else "R"
            print(
                f"NAV: obstacle at {center_cm} cm (L={left_cm}, R={right_cm}); "
                f"hard turn {avoid_dir} {OBSTACLE_TURN_DEG:.0f} deg",
                flush=True,
            )
            do_turn(avoid_dir, OBSTACLE_TURN_DEG, max_deg=MAX_HARD_TURN_DEG, abort_if_tag_lost=False)
            time.sleep(0.15)
            continue

        # Urgent/sharp bearing error: stop and make a hard pivot turn
        if abs(bearing) >= SHARP_TURN_DEG:
            send("x")
            direction = "R" if bearing > 0 else "L"
            print(f"NAV: sharp bearing {bearing:+.1f} deg; hard turn {direction}", flush=True)
            if not do_turn(direction, abs(bearing), max_deg=MAX_HARD_TURN_DEG, abort_if_tag_lost=True):
                send("x")
                time.sleep(0.2)
            continue

        # Dynamic speed-differential steering while moving toward the tag
        base_pwm = BASE_DRIVE_PWM if distance > 70.0 else MIN_DRIVE_PWM
        steer = max(-MAX_STEER_PWM, min(MAX_STEER_PWM, int(round(STEER_KP * bearing))))
        left_pwm = max(0, min(220, base_pwm + steer))
        right_pwm = max(0, min(220, base_pwm - steer))
        send(f"c{left_pwm},{right_pwm}")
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
        if now - last_print >= STATUS_PRINT_INTERVAL_S:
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
