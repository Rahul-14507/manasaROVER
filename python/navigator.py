"""Persistent hospital floor map, BFS routing, and Teach-and-Repeat recorder."""

import json
import math
import os
import threading
from collections import deque

WHEEL_DIAMETER_CM = 6.5
ENCODER_PULSES_PER_REV = 20.0
CM_PER_TICK = (math.pi * WHEEL_DIAMETER_CM) / ENCODER_PULSES_PER_REV

SEG_MIN_DIST_CM = 25.0
SEG_MIN_YAW_DEG = 8.0
SEG_FLUSH_MIN_CM = 3.0


def wrap_angle_180(deg: float) -> float:
    return ((float(deg) + 180.0) % 360.0) - 180.0


class HospitalMap:
    """Thread-safe persistent topological map with polyline edges."""

    def __init__(self, path: str):
        self.path = path
        self.lock = threading.RLock()
        self.nodes = {}  # str(tag_id) -> {"tag_id": int, "name": str, "is_room": bool, "dock_yaw": float}
        self.edges = []  # [{"from_tag": int, "to_tag": int, ...}]
        self.load()

    def load(self):
        with self.lock:
            if not os.path.exists(self.path):
                self.nodes = {
                    "0": {
                        "tag_id": 0,
                        "name": "Pharmacy Base",
                        "is_room": False,
                        "dock_yaw": 0.0,
                    }
                }
                self.edges = []
                self.save()
                return
            try:
                with open(self.path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                self.nodes = data.get("nodes", {})
                self.edges = data.get("edges", [])
            except (OSError, json.JSONDecodeError) as exc:
                print(f"MAP: failed to load {self.path}: {exc}", flush=True)
                self.nodes = {}
                self.edges = []

    def save(self):
        with self.lock:
            tmp = self.path + ".tmp"
            payload = {"nodes": self.nodes, "edges": self.edges}
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(payload, f, indent=2)
            os.replace(tmp, self.path)

    def upsert_node(self, tag_id: int, name: str, is_room: bool = True, dock_yaw: float = 0.0):
        with self.lock:
            key = str(int(tag_id))
            self.nodes[key] = {
                "tag_id": int(tag_id),
                "name": name.strip() or f"Tag {tag_id}",
                "is_room": bool(is_room),
                "dock_yaw": round(wrap_angle_180(dock_yaw), 2),
            }
            self.save()

    def delete_node(self, tag_id: int):
        with self.lock:
            tid = int(tag_id)
            self.nodes.pop(str(tid), None)
            self.edges = [
                e for e in self.edges if e["from_tag"] != tid and e["to_tag"] != tid
            ]
            self.save()

    @staticmethod
    def _reverse_segments(segments: list) -> list:
        """Segments for walking the recorded path backwards."""
        rev = []
        for seg in reversed(segments):
            if int(seg.get("dir", 1)) >= 0:
                yaw = wrap_angle_180(seg["yaw"] + 180.0)
            else:
                yaw = wrap_angle_180(seg["yaw"])
            rev.append({"cm": seg["cm"], "yaw": round(yaw, 2), "dir": 1})
        return rev

    def upsert_edge(
        self,
        from_tag: int,
        to_tag: int,
        start_yaw: float,
        end_yaw: float,
        segments: list,
        create_reverse: bool = True,
    ):
        with self.lock:
            ft, tt = int(from_tag), int(to_tag)
            self.edges = [
                e for e in self.edges if not (e["from_tag"] == ft and e["to_tag"] == tt)
            ]
            self.edges.append(
                {
                    "from_tag": ft,
                    "to_tag": tt,
                    "start_yaw": round(wrap_angle_180(start_yaw), 2),
                    "dock_facing_yaw": round(wrap_angle_180(start_yaw), 2),
                    "end_yaw": round(wrap_angle_180(end_yaw), 2),
                    "segments": segments,
                    "auto_reverse": False,
                }
            )
            if create_reverse and ft != tt:
                has_manual_reverse = any(
                    e["from_tag"] == tt and e["to_tag"] == ft and not e.get("auto_reverse", False)
                    for e in self.edges
                )
                if not has_manual_reverse:
                    self.edges = [
                        e for e in self.edges if not (e["from_tag"] == tt and e["to_tag"] == ft)
                    ]
                    self.edges.append(
                        {
                            "from_tag": tt,
                            "to_tag": ft,
                            "start_yaw": round(wrap_angle_180(end_yaw + 180.0), 2),
                            "dock_facing_yaw": round(wrap_angle_180(end_yaw), 2),
                            "end_yaw": round(wrap_angle_180(start_yaw), 2),
                            "segments": self._reverse_segments(segments),
                            "auto_reverse": True,
                        }
                    )
            self.save()

    def delete_edge(self, from_tag: int, to_tag: int):
        with self.lock:
            ft, tt = int(from_tag), int(to_tag)
            self.edges = [
                e for e in self.edges if not (e["from_tag"] == ft and e["to_tag"] == tt)
            ]
            self.save()

    def find_path(self, start_tag: int, dest_tag: int):
        """Return list of edge dicts from start_tag to dest_tag via BFS, or None."""
        with self.lock:
            st, dt = int(start_tag), int(dest_tag)
            if st == dt:
                return []
            adj = {}
            for e in self.edges:
                adj.setdefault(e["from_tag"], []).append(e)

            queue = deque([(st, [])])
            visited = {st}
            while queue:
                cur, path = queue.popleft()
                for edge in adj.get(cur, []):
                    nxt = edge["to_tag"]
                    if nxt in visited:
                        continue
                    new_path = path + [dict(edge)]
                    if nxt == dt:
                        return new_path
                    visited.add(nxt)
                    queue.append((nxt, new_path))
            return None

    def summary(self):
        with self.lock:
            nodes_list = sorted(self.nodes.values(), key=lambda n: n["tag_id"])
            edges_summary = [
                {
                    "from_tag": e["from_tag"],
                    "to_tag": e["to_tag"],
                    "segments_count": len(e.get("segments", [])),
                    "total_cm": round(sum(s.get("cm", 0.0) for s in e.get("segments", [])), 1),
                    "auto_reverse": e.get("auto_reverse", False),
                }
                for e in self.edges
            ]
            return {"nodes": nodes_list, "edges": edges_summary}


class PathRecorder:
    """Thread-safe recorder for polyline (cm, yaw, dir) segments."""

    def __init__(self):
        self.lock = threading.RLock()
        self.active = False
        self.paused = False
        self.from_tag = None
        self.start_yaw = 0.0
        self.segments = []
        self.total_cm = 0.0
        self._last_l = None
        self._last_r = None
        self._last_yaw = None
        self._seg_cm = 0.0
        self._seg_yaw = 0.0
        self._seg_dir = 1

    def start(self, from_tag: int, start_yaw: float, left_ticks, right_ticks):
        with self.lock:
            self.active = True
            self.paused = False
            self.from_tag = int(from_tag)
            self.start_yaw = wrap_angle_180(start_yaw)
            self.segments = []
            self.total_cm = 0.0
            self._last_l = left_ticks
            self._last_r = right_ticks
            self._last_yaw = self.start_yaw
            self._seg_cm = 0.0
            self._seg_yaw = self.start_yaw
            self._seg_dir = 1

    def _flush_segment(self, force_yaw: float):
        if self._seg_cm >= SEG_FLUSH_MIN_CM:
            self.segments.append(
                {
                    "cm": round(self._seg_cm, 1),
                    "yaw": round(wrap_angle_180(force_yaw), 2),
                    "dir": self._seg_dir,
                }
            )
        self._seg_cm = 0.0

    def update(self, left_ticks, right_ticks, yaw_deg, drive_dir: int):
        """Update with latest encoder ticks, IMU yaw, and drive direction (+1 fwd, -1 rev, 0 spot turn/idle)."""
        with self.lock:
            if (
                not self.active
                or self.paused
                or left_ticks is None
                or right_ticks is None
                or yaw_deg is None
            ):
                return
            yaw = wrap_angle_180(yaw_deg)
            self._last_yaw = yaw

            if self._last_l is None or self._last_r is None:
                self._last_l = left_ticks
                self._last_r = right_ticks
                self._seg_yaw = yaw
                return

            dl = max(0, left_ticks - self._last_l)
            dr = max(0, right_ticks - self._last_r)
            self._last_l = left_ticks
            self._last_r = right_ticks

            if drive_dir == 0:
                if self._seg_cm >= SEG_FLUSH_MIN_CM and abs(wrap_angle_180(yaw - self._seg_yaw)) >= SEG_MIN_YAW_DEG:
                    self._flush_segment(self._seg_yaw)
                    self._seg_yaw = yaw
                elif self._seg_cm < SEG_FLUSH_MIN_CM:
                    self._seg_yaw = yaw
                return

            step_cm = ((dl + dr) * 0.5) * CM_PER_TICK
            if step_cm <= 0.0:
                return

            if self._seg_cm > 0.0 and drive_dir != self._seg_dir:
                self._flush_segment(self._seg_yaw)
                self._seg_yaw = yaw

            self._seg_dir = drive_dir
            self._seg_cm += step_cm
            self.total_cm += step_cm

            yaw_delta = abs(wrap_angle_180(yaw - self._seg_yaw))
            if self._seg_cm >= SEG_MIN_DIST_CM or yaw_delta >= SEG_MIN_YAW_DEG:
                self._flush_segment(yaw)
                self._seg_yaw = yaw

    def pause(self):
        """Stop collecting when auto-docking starts while keeping recorded segments."""
        with self.lock:
            if not self.active or self.paused:
                return
            if self._last_yaw is not None:
                self._flush_segment(self._last_yaw)
            self.paused = True

    def finish(self, end_yaw: float):
        with self.lock:
            if not self.active:
                return None
            if not self.paused:
                heading = self._last_yaw if self._last_yaw is not None else end_yaw
                self._flush_segment(heading)
            result = {
                "from_tag": self.from_tag,
                "start_yaw": self.start_yaw,
                "end_yaw": wrap_angle_180(end_yaw),
                "segments": list(self.segments),
            }
            self.active = False
            self.paused = False
            return result

    def cancel(self):
        with self.lock:
            self.active = False
            self.paused = False
            self.segments = []
            self.total_cm = 0.0
            self._seg_cm = 0.0

    def status(self):
        with self.lock:
            return {
                "active": self.active,
                "paused": self.paused,
                "from_tag": self.from_tag,
                "segments_count": len(self.segments),
                "pending_cm": round(self._seg_cm, 1),
                "total_cm": round(self.total_cm, 1),
            }
