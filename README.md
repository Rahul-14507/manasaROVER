# ROVER IIIT-B (`manasaROVER`)

Autonomous hospital medicine-delivery rover built on the **Arduino Uno Q** (Linux host + STM32 MCU communicating over `Arduino_RouterBridge`). The system combines **AprilTag (`36h11`)** visual docking, **MPU6500 IMU** closed-loop heading control, wheel encoder odometry, **3x HC-SR04** ultrasonic sensing, a servo-actuated medicine box lock, and a **Teach-and-Repeat** floor mapper controlled through a dual-stick web telemetry console.

---

## 1. System Architecture

The rover is divided into a high-level Linux navigation/vision application (`python/main.py`, `python/navigator.py`) and a real-time STM32 motion controller (`sketch/sketch.ino`):

```text

+-----------------------------------------------------------------------------+
| Arduino Uno Q - Linux Host (python/main.py & python/navigator.py) |
| |
| Camera Thread (camera_worker, 640x480 @ /dev/video0..N) |
| - Detects AprilTag 36h11 markers (TAG_SIZE_CM = 15.0 cm) |
| - Computes bearing (deg), distance (cm), and target_yaw per tag |
| |
| Navigation State Machine (navigation_worker) |
| - Mutually exclusive flows: DOCKING_0 | RECORD_DOCKING | DELIVERING |
| - MANUAL dual-stick / keyboard drive + PathRecorder segment capture |
| - dock_at_tag() + active scan_for_tag() left/right nudge recovery |
| - execute_delivery() + replay_edge() + BFS routing (HospitalMap) |
| |
| Web RC Server (port 8080) |
| - GET / Dual-stick RC console, map recorder, and live telemetry |
| - GET /video MJPEG camera feed |
| - GET /status JSON state snapshot (polled at 200 ms) |
| - POST /api/\* Dock, record, map management, delivery, lock, and manual |
+--------------------------------------+--------------------------------------+
| Arduino_RouterBridge ("cmd" / "evt")
+--------------------------------------v--------------------------------------+
| Arduino Uno Q - STM32 MCU (sketch/sketch.ino, arduino:zephyr) |
| |
| - MPU6500 IMU (I2C 0x68): 200 Hz gyro-Z integration for yawAngle |
| - 3x HC-SR04 ultrasonics (Left / Center / Right) @ ~33 Hz round-robin |
| - 2x Wheel encoders (A2 / A3): 20 ticks/rev, 6.5 cm wheel (~1.021 cm/tick) |
| - TB6612FNG dual H-bridge motor driver (150 PWM cruise / 255 PWM pivot) |
| - Closed-loop controllers: updateDrive() (dF/dG) & updateTurnController() |
| - Medicine box lock servo (A4): kL (10 deg) / kU (100 deg) |
| - 10 Hz telemetry packet: o,dist,yaw,L,C,R,state,imuReady,lt,rt |
+-----------------------------------------------------------------------------+

```

---

## 2. User Operating Workflow

The web dashboard (`http://<uno-q-ip>:8080/`) enforces a **mutually exclusive workflow** so docking, recording, and autonomous delivery never overlap:

### Step 1: Dock at Pharmacy Base (`Tag 0`)
1. Place the rover facing **Tag 0** (`Pharmacy Base`).
2. Click **`DOCK (TAG 0)`**.
   - While active (`DOCKING_0`), **`REC PATH`**, **`DELIVER`**, **`RETURN (0)`**, and manual controls are disabled.
   - The rover aligns `Tag 0` to frame center (`+/-4.0 deg`) and stops at `70.0 cm`.
3. Once Tag 0 is docked, **`DOCK (TAG 0)`** disables and **`REC PATH`** enables.

### Step 2: Teach a Route (`REC PATH` -> Auto-Dock -> `SAVE ROOM & PATH`)
1. Click **`REC PATH`** to begin recording from `Tag 0` (the **`SAVE ROOM & PATH`** fields remain disabled until a new tag is docked).
2. Drive the rover along the desired route around furniture or corners toward the destination room tag using the on-screen joysticks or keyboard shortcuts (`W`/`S` throttle, `A`/`D` spin, `Q`/`E` curve, `-15 deg` / `+15 deg` trim buttons).
3. As soon as the next AprilTag (`!= 0`) enters the camera frame (`<= 400 cm` after moving `>= 10 cm` or `>= 1.0 s`):
   - Manual controls lock immediately and `PathRecorder` pauses while capturing the spot heading (`spot_yaw`) toward that tag.
   - The rover autonomously runs `dock_at_tag()` to settle centered at `70.0 cm` in front of the destination tag.
4. Once docked (`READY_TO_SAVE`), **`SAVE ROOM & PATH`** enables. Enter the destination Tag ID and room name (e.g., `Room 101`), keep `Room` checked, and click **`SAVE ROOM & PATH`**.
   - Both the forward edge (`0 -> N`) and an automatically generated return edge (`N -> 0`) are persisted to `python/hospital_map.json`.

### Step 3: Autonomous Delivery (`DELIVER` / `RETURN (0)`)
1. Select a saved destination from the dispatch dropdown and click **`DELIVER`** (or **`RETURN (0)`** to return to `Tag 0`).
2. The rover:
   1. First **docks onto its starting tag** (default `Tag 0`) to remove any initial position or heading drift before replaying the route.
   2. Traverses each BFS graph leg (`replay_edge`) while continuously monitoring the camera for the target tag.
   3. Turns toward the learned `spot_yaw` and runs a **side-biased nudge scan** if the target tag is not immediately in view.
   4. Executes precision visual docking (`dock_at_tag`) at the destination tag.
   5. If arriving at a room (`dest_tag != 0`), automatically unlocks the medicine box (`kU`) and displays a **`DESTINATION REACHED`** confirmation modal on the dashboard.

### Manual Controls & Safety
- **Emergency Stop**: `STOP (SPACE)` button or `Spacebar` aborts any active dock, record, or delivery task and switches to `MANUAL` mode.
- **Direct PWM Watchdog**: Manual motion requires a continuous client heartbeat; if browser updates stop for `0.55 s` (Python) or `1.0 s` (STM32 `h1000`), motors halt automatically.
- **Medicine Box Lock**: `LOCK BOX` (`kL`) / `UNLOCK BOX` (`kU`) buttons manually lock or release the delivery compartment servo.

---

## 3. Internal Navigation & Control Design

### Two-Stage Visual Docking (`dock_at_tag`)
1. **Stage 1 (Approach, `dist > 72.0 cm`)**:
   - Computes target heading `wrap_angle_180(yaw_now - bearing)` and issues `dG<cm>,<target_yaw>` at `150` PWM when `|bearing| < 20.0 deg`.
   - When `|bearing| >= 20.0 deg`, executes bounded gyro pivots (`max 15.0 deg` per step) so the tag never sweeps outside the camera's `65 deg` horizontal FOV.
   - Blind coasting on dropped frames during docking is capped at `0.25 s` so blurred frames are tolerated without driving past the tag.
2. **Stage 2 (Precision Settle, `dist <= 72.0 cm`)**:
   - Halts and averages fresh detections (`_sample_fresh_tag`) to eliminate motion blur and stops within `70.0 +/- 5.0 cm` distance and `+/-4.0 deg` bearing (`ALIGN_TOLERANCE_DEG`).
   - If too close (`< 65.0 cm`) or too far off-axis (`> 20.0 deg`), backs up briefly (`150` PWM reverse) before re-centering.

### Active Left/Right Nudge Scan (`scan_for_tag`)
If a tag leaves the camera frame during docking, or is not yet visible at the end of path replay, `scan_for_tag()` acts like a body-mounted panning sweep:
1. Halts and dwells `~0.25 s` to check whether the loss was temporary frame blur.
2. If the tag was last seen nearby (`< 90 cm` or center sonar `<= 55 cm`), backs up slightly to widen the camera's view.
3. Sweeps left and right around the current IMU yaw using incremental `turn_to_yaw(..., watch_tag_id=tid)` steps with brief stationary camera dwells:
   - **`oscillate` mode** (docking recovery): `[+/-12, +/-24, +/-38, +/-55, +/-75]` deg, starting in the direction of `last_seen_bearing`.
   - **`side_bias` mode** (route replay): `[+12, +24, +38, +54, -15, +72, -32, +92, -52]` deg anchored to the learned overall turn side (`L` or `R`), checking that side thoroughly before sweeping the opposite side.
4. Stops rotation mid-turn the moment the tag enters the frame, trims the facing error, and resumes `dock_at_tag()`.

### Teach-and-Repeat Path Learning (`navigator.py`)
- **Segment Recording & Simplification (`PathRecorder`, `simplify_segments`)**:
  - `on_evt()` feeds 10 Hz encoder ticks (`left_ticks`, `right_ticks`), IMU `yaw_deg`, and manual direction (`+1` forward, `-1` reverse, `0` idle/spin) into `PathRecorder.update()`, including up to `0.30 s` of straight post-stop coasting ticks and `0.25 s` `e` polls while recording.
  - Consecutive segments smaller than `5.0 cm` are filtered and collinear segments differing by `< 15.0 deg` (or `< 14.0 cm` and `< 24.0 deg`) are merged into longer straight legs so replay does not jitter on manual key taps.
- **Learned Turn Metadata (`spot_yaw` & `turn_side`)**:
  - When a tag enters the frame during recording, `recorder.pause(spot_yaw=...)` saves the world heading toward that tag *before* docking moves the rover.
  - `HospitalMap.upsert_edge()` computes the net turn direction (`turn_side = "L" | "R" | "CENTER"`) for both the recorded edge and its auto-generated reverse edge (`to_tag -> from_tag`).
- **Drift-Compensated Replay (`execute_delivery`, `replay_edge`)**:
  - Before driving, `yaw_offset = expected_dock_yaw - current_tag_facing` aligns the recorded map coordinate frame to the rover's current IMU heading relative to the starting tag.
  - Straight aligned segments chain smoothly (`CHAIN_LEAD_CM = 30.0` cm) without intermediate braking, and every segment checks continuously for the target tag (`EARLY_TAG_MAX_CM = 400.0` cm) and front obstacles (`REPLAY_OBSTACLE_STOP_CM = 30.0` cm).

---

## 4. Hardware & Pin Connections (Arduino Uno Q)

### Motor Driver (TB6612FNG Dual H-Bridge)
Channels are mapped in firmware so `IN1/IN2/ENA` drives physical **Left** motors and `IN3/IN4/ENB` drives physical **Right** motors:

| Driver Pin | Uno Q Pin | Function |
| --- | --- | --- |
| `BIN1` (`IN1` in sketch) | `8` | Left motors direction A |
| `BIN2` (`IN2` in sketch) | `7` | Left motors direction B |
| `PWMB` (`ENA` in sketch) | `6` | Left motors PWM (`150` cruise / `255` spin) |
| `AIN1` (`IN3` in sketch) | `10` | Right motors direction A |
| `AIN2` (`IN4` in sketch) | `9` | Right motors direction B |
| `PWMA` (`ENB` in sketch) | `11` | Right motors PWM (`150` cruise / `255` spin) |
| `STBY` | `VCC` / `3.3V` | Logic enable |

### Ultrasonic Sensors (3x HC-SR04)
| Sensor | `TRIG` Pin | `ECHO` Pin | Notes |
| --- | --- | --- | --- |
| Center | `3` | `2` | Gates forward drive (`<= 30 cm`); disabled during `turnActive` |
| Left | `4` | `5` | Used for obstacle side clearance comparison |
| Right | `12` | `13` | Used for obstacle side clearance comparison |

### Encoders, Lock Servo, IMU & Camera
| Peripheral | Interface / Pin | Configuration |
| --- | --- | --- |
| Left Wheel Encoder | `A2` (`RISING` ISR) | 20 pulses/rev, `6.5 cm` wheel diameter (~`1.021 cm/tick`) |
| Right Wheel Encoder | `A3` (`RISING` ISR) | 20 pulses/rev, `5000 us` debounce gap |
| Medicine Box Servo | `A4` | `LOCK_ANGLE = 10 deg`, `UNLOCK_ANGLE = 100 deg` |
| MPU6500 IMU | Dedicated I2C (`SDA`/`SCL`) | Address `0x68`, calibrated on boot (`+/-500 dps` gyro) |
| USB Camera | USB-C Hub (`/dev/video0` fallback loop) | `640x480` MJPEG/V4L2 (`65.0 deg` horizontal FOV) |

### Coordinate Sign & Motor Orientation Reference
- **IMU Yaw Sign (`LEFT_TURN_YAW_SIGN = +1`)**: Rotating the chassis counter-clockwise (left) causes the mounted MPU6500's `yawAngle` to increase positively (`+`). Turning clockwise (right) decreases `yawAngle` (`-`).
- **Camera Bearing to Target Yaw**: Image bearing increases positively to the right of frame center (`cx > FRAME_W / 2`). Because turning right decreases `yawAngle`, Python computes `target_yaw = wrap_angle_180(yaw_now - bearing)`.
- **Motor Polarity**: `IN1/IN2/ENA` (`8/7/6`) and `IN3/IN4/ENB` (`10/9/11`) were swapped in `sketch/sketch.ino` to match physical left and right motor sides without rewiring the harness; if one wheel pair spins backwards, swap `AO1`/`AO2` (or `BO1`/`BO2`) or the corresponding `IN` pin pair.

---

## 5. Communication Reference

### HTTP API (`python/main.py`, Port `8080`)
| Method & Path | Description |
| --- | --- |
| `GET /` | Web RC control deck and live telemetry dashboard |
| `GET /video` | Live MJPEG stream with AprilTag bounding overlays |
| `GET /status` | Full telemetry, recording state, and map JSON |
| `POST /api/dock0` | Start autonomous docking at `Tag 0` |
| `POST /api/record/start` | Begin route recording from docked `Tag 0` |
| `POST /api/record/stop` | Cancel (`save: false`) or persist recorded edge & room (`save: true`) |
| `POST /api/deliver` | Dispatch autonomous delivery to `dest_tag` |
| `POST /api/manual` | Dual-stick or button manual control (`stop`, `stick`, `nudge_l`, `nudge_r`, etc.) |
| `POST /api/mode` | Switch mode (`MANUAL` or `TAG_FOLLOW`) and cancel active missions |
| `POST /api/lock` | Command medicine box servo (`lock: true/false`) |
| `POST /api/map/delete_node` | Remove a saved tag node and its connected edges |

### MCU Bridge Protocol (`sketch/sketch.ino` <-> `Arduino_RouterBridge`)
| Command (`Host -> MCU`) | Description |
| --- | --- |
| `dG<cm>,<yaw>` | Closed-loop IMU-guided drive to `yaw` for `cm` (stops `5.0 cm` early via `DRIVE_STOP_LEAD_CM`) |
| `dF<cm>` | Straight IMU-locked drive using current heading |
| `dH<deg>` | Offset active `driveHoldYaw` by `deg` |
| `tL<deg>` / `tR<deg>` | Gyro-controlled pivot turn Left / Right (`1.0..179.0 deg`, `255` PWM, active brake + settle nudges) |
| `c<L>,<R>` | Direct motor PWM (`-255..255`), protected by watchdog timeout |
| `x` | Cancel active drive/turn and halt motors |
| `e` / `w<ms>` | Query encoder ticks / configure periodic wheel RPM reporting interval |
| `h<ms>` / `y<deg>` / `z` | Set manual watchdog timeout / set yaw / re-zero gyro bias |
| `kL` / `kU` | Lock (`10 deg`) / Unlock (`100 deg`) compartment servo |

Periodic MCU telemetry is emitted at **10 Hz** in the format:
`o,<drive_cm>,<yaw_deg>,<left_cm>,<center_cm>,<right_cm>,<motion_state>,<imu_ready>,<left_ticks>,<right_ticks>`

---

## 6. Setup & Running

1. **Dependencies (`python/requirements.txt`)**:
   - `opencv-contrib-python-headless`
   - `numpy`
2. **Flash & Launch**:
   - Open the project in **Arduino App Lab** (`app.yaml` exposes port `8080`), compile/flash `sketch/sketch.ino` to the STM32 side, and run `python/main.py` on the Linux side.
3. **Dashboard Access**:
   - Open `http://<uno-q-ip>:8080/` in a desktop or tablet browser.
   - After software updates that change edge metadata (`spot_yaw`, `turn_side`), delete any old `python/hospital_map.json` and re-record routes from `DOCK (TAG 0)` -> `REC PATH`.
```
