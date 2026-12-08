# ROVER IIIT-B (`manasaROVER`)

Autonomous AprilTag-tracking rover built on the **Arduino Uno Q** (Linux host + STM32 MCU via `Arduino_RouterBridge`), featuring closed-loop **MPU6500 IMU** heading guidance, 3× ultrasonic obstacle avoidance, wheel encoders, optocoupler relay motor-supply power switching, and a real-time web telemetry dashboard.

---

## 1. System Architecture

The rover is split into two cooperating halves on the Arduino Uno Q:

```text
+-----------------------------------------------------------------------+
|  Arduino Uno Q — Linux Side (python/main.py)                          |
|                                                                       |
|  USB Camera (/dev/video0, 640x480)                                    |
|    └─> camera_worker(): AprilTag 36h11 (ID 0) detection               |
|         └─> computes bearing (deg), distance (cm), target_yaw         |
|                                                                       |
|  navigation_worker() (10 Hz)                                          |
|    ├─ Tag visible (>45 cm) ──> IMU-guided drive: dG<cm>,<target_yaw>  |
|    ├─ Frame drop (vibration) ─> IMU_COASTING up to 1.8 s (0.6s close) |
|    ├─ Front obstacle <=35 cm ─> brief reverse + hard turn (tL / tR)   |
|    └─ Tag lost / <=45 cm     ─> stop (x); relay shuts off after 5 s    |
|                                                                       |
|  HTTP Server (port 8080)                                              |
|    ├─ GET /       ─> Live HTML Telemetry Dashboard                    |
|    ├─ GET /video  ─> MJPEG Camera Stream                              |
|    └─ GET /status ─> Live JSON Telemetry                              |
+-----------------------------------+-----------------------------------+
                                    |  Arduino_RouterBridge ("cmd" / "evt")
+-----------------------------------v-----------------------------------+
|  Arduino Uno Q — STM32 MCU Side (sketch/sketch.ino, arduino:zephyr)   |
|                                                                       |
|  - MPU6500 (I2C 0x68): 200 Hz gyro Z integration for yawAngle         |
|  - 3× Ultrasonic sensors (Left / Center / Right) @ ~33 Hz round-robin |
|  - Wheel encoders (A2 / A3) for distance & RPM                        |
|  - Closed-loop controllers:                                           |
|      * updateDrive() (dF / dG): PD heading hold + launch boost        |
|      * updateTurnController() (tL / tR): gyro pivot + brake + nudge   |
|  - Optocoupler Relay (A0): powers driver on demand, 5 s off holdoff   |
|  - 10 Hz telemetry packet: o,dist,yaw,L,C,R,state,imuReady,relayOn    |
+-----------------------------------------------------------------------+
```

---

## 2. Pin Connections (Arduino Uno Q)

### Motor Driver (L298N / Dual H-Bridge)
| Signal | Uno Q Pin | Notes |
| --- | --- | --- |
| `IN1` (Left A) | `8` | Swapped from `10` so `IN1/IN2/ENA` maps to physical **Left** |
| `IN2` (Left B) | `7` | Swapped from `9` |
| `ENA` (Left PWM) | `6` | Swapped from `11` |
| `IN3` (Right A) | `10` | Swapped from `8` so `IN3/IN4/ENB` maps to physical **Right** |
| `IN4` (Right B) | `9` | Swapped from `7` |
| `ENB` (Right PWM) | `11` | Swapped from `6` |

### Motor Supply Relay (2-Channel Optocoupler Module — Channel 1)
The motor driver is powered separately by 4× 18650 cells switched through Channel 1 of a 5V optocoupler relay (`SRD-05VDC-SL-C`):

| Relay Pin | Connection | Notes |
| --- | --- | --- |
| `IN1` | `A0` | `MOTOR_RELAY_PIN = A0` (Active-LOW: `LOW` = ON, `HIGH` = OFF) |
| `VCC` | Uno Q `3.3V` *(recommended)* | Match Uno Q 3.3V GPIO logic (remove `JD-VCC`–`VCC` jumper) |
| `JD-VCC` | External `5V` (power bank) | Energizes the 5V relay coil |
| `GND` | **Shared `GND`** | Must tie **Uno Q `GND` + 5V supply `GND` + Relay `GND`** together |
| `COM` / `NO` | 4× 18650 `+` → Driver `+V` | Load side rated up to 30V DC / 10A |

> **Holdoff behavior:** The relay switches ON immediately (with a `40 ms` power-up settle) whenever motors are commanded, and waits **`5000 ms` (5 s)** after motion stops before switching OFF so brief pauses/turns don't cut power.

### Ultrasonic Sensors (3× HC-SR04)
| Sensor | `TRIG` Pin | `ECHO` Pin |
| --- | --- | --- |
| Center | `3` | `2` |
| Left | `4` | `5` |
| Right | `12` | `13` |

### Encoders, Lock Servo & IMU
| Peripheral | Uno Q Pin(s) | Notes |
| --- | --- | --- |
| Left Encoder | `A2` | Hardware interrupt (`RISING`), `20` pulses/wheel rev, `6.5 cm` wheel |
| Right Encoder | `A3` | Hardware interrupt (`RISING`) |
| Door Lock Servo | `A4` | `LOCK_ANGLE = 10°`, `UNLOCK_ANGLE = 100°` |
| MPU6500 IMU | Dedicated I2C (`SDA`/`SCL`) | Address `0x68`, calibrated at startup |
| Free Pins | `A1`, `0`, `1` | `A1` available for Relay Channel 2 |

---

## 3. Why Motor Channels & IMU Yaw Signs Were Inverted

During integration, two hardware orientation mismatches caused the rover to turn **left** when the AprilTag was on the **right** (`bearing > 0`):

1. **Swapped Motor Channels (`IN1/IN2/ENA` vs `IN3/IN4/ENB`)**:
   - Even in open-loop `PWM_TRACKING` (`c<left>,<right>`), commanding higher forward PWM on `IN1/IN2/ENA` (`left > right`, intended to turn right) caused the rover to steer left.
   - This showed that `10/9/11` was physically wired to the right motors and `8/7/6` to the left motors. Swapping them in `sketch/sketch.ino` aligned software `left`/`right` with the physical chassis without rewiring.

2. **Inverted IMU Orientation (`LEFT_TURN_YAW_SIGN = +1`) & Target Yaw (`yaw - bearing`)**:
   - Rotating the rover **left** (counter-clockwise from above) causes the onboard MPU6500's `yawAngle` to **increase positively (`+`)**, whereas the original firmware assumed `LEFT_TURN_YAW_SIGN = -1`.
   - Changing `LEFT_TURN_YAW_SIGN` to **`+1`** in `sketch/sketch.ino` ensures both `updateTurnController()` (`tL`/`tR`) and `updateDrive()` (`dF`/`dG`) steer in the true direction of `yawAngle`.
   - On the Python side (`python/main.py`), because turning right (`bearing > 0`) **decreases** `yawAngle` and turning left (`bearing < 0`) **increases** `yawAngle`, the target heading is:
     ```python
     target_yaw = wrap_angle_180(yaw_now - bearing)
     ```

---

## 4. Navigation & Vibration-Resilient IMU Tracking

1. **Continuous IMU-Guided Drive (`dG<cm>,<target_yaw>`)**:
   - Rather than stopping to pivot on small angle errors, Python sends `dG` updates at ~10 Hz while driving (`DRIVE_PWM_MAX = 135`, `HEADING_KP = 5.0`, `HEADING_KD = 0.4`).
   - A **launch boost** (`DRIVE_LAUNCH_PWM = 185` for the first `3.0 cm`) overcomes static friction on a heavy 4WD chassis when starting from a halt.
   - As the rover approaches `STOP_DISTANCE_CM = 45.0 cm` (with `DRIVE_STOP_LEAD_CM = 10.0 cm`), PWM ramps down smoothly to `110` and brakes cleanly before hitting the tag.
2. **Coasting Through Camera Blur (`IMU_COASTING`)**:
   - If chassis vibrations briefly cause AprilTag detection dropouts (`0.45 s <= tag_age < 1.8 s`, capped at `0.6 s` when `< 70 cm`), the rover keeps driving along its last locked `target_yaw` using the onboard MPU6500 until a sharp frame re-acquires the tag.
3. **Obstacle Avoidance (`OBSTACLE_STOP_CM = 35.0 cm`)**:
   - When the center ultrasonic sensor detects an obstacle within `35 cm` while tracking, the rover stops, backs up briefly (`c-185,-185` for `0.25 s`) to clear the obstacle and break static tire friction, then executes a full-power (`255` PWM) IMU pivot turn toward the clearer side (`left_cm` vs `right_cm`).

---

## 5. Web Dashboard & Bridge Commands

Start the app via Arduino App Lab (or `python/main.py` + `sketch/sketch.ino`), then open:
- **Live Dashboard:** `http://<uno-q-ip>:8080/` (live camera feed + 200 ms polling of IMU, AprilTag, ultrasonics, encoders, relay, and nav state)
- **Raw MJPEG Stream:** `http://<uno-q-ip>:8080/video`
- **JSON Status:** `http://<uno-q-ip>:8080/status`

### MCU Bridge Command Summary
| Command | Description |
| --- | --- |
| `dG<cm>,<yaw>` | Continuous IMU-guided drive to `yaw` for `cm` distance |
| `dF<cm>` | Straight IMU-locked drive for `cm` distance |
| `dH<deg>` | Offset active `driveHoldYaw` by `deg` |
| `tL<deg>` / `tR<deg>` | Hard IMU pivot turn Left / Right by `deg` |
| `c<L>,<R>` | Direct differential motor PWM (`-255..255`), protected by `commandTimeoutMs` |
| `x` | Cancel active drive/turn and stop motors |
| `e` | Report cumulative left/right encoder ticks (`e<L>,<R>`) |
| `w<ms>` | Set periodic wheel RPM report interval (`w<L>,<R>`) |
| `h<ms>` | Set direct-PWM watchdog timeout (`DEFAULT_COMMAND_TIMEOUT_MS = 700`) |
| `y<deg>` / `z` | Set current yaw / re-zero gyro bias |
| `kL` / `kU` | Lock / Unlock servo (`A4`) |
