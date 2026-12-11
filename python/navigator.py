"""Persistent hospital floor map, BFS routing, and Teach-and-Repeat recorder."""

import json
import math
import os
import threading
import time
from collections import deque

WHEEL_DIAMETER_CM = 6.5
ENCODER_PULSES_PER_REV = 20.0
CM_PER_TICK = (math.pi * WHEEL_DIAMETER_CM) / ENCODER_PULSES_PER_REV

SEG_MIN_DIST_CM = 25.0
SEG_MIN_YAW_DEG = 8.0
SEG_FLUSH_MIN_CM = 5.0
SEG_MERGE_YAW_DEG = 15.0


def wrap_angle_180(deg: float) -> float:
    return ((float(deg) + 180.0) % 360.0) - 180.0


def simplify_segments(segments: list) -> list:
    """Merge jittery same-direction micro-segments into clean straight legs."""
    cleaned = [dict(s) for s in segments if float(s.get("cm", 0.0)) >= SEG_FLUSH_MIN_CM]
    if not cleaned and segments:
        cleaned = [dict(s) for s in segments if float(s.get("cm", 0.0)) >= 1.0]
    if not cleaned:
        return []

    merged = [cleaned[0]]
    for seg in cleaned[1:]:
        prev = merged[-1]
        cur_dir = int(seg.get("dir", 1))
        prev_dir = int(prev.get("dir", 1))
        cur_cm = float(seg.get("cm", 0.0))
        prev_cm = float(prev.get("cm", 0.0))
        yaw_diff = wrap_angle_180(float(seg["yaw"]) - float(prev["yaw"]))
        same_heading = abs(yaw_diff) < SEG_MERGE_YAW_DEG or (
            min(cur_cm, prev_cm) < 14.0 and abs(yaw_diff) < 24.0
        )
        if cur_dir == prev_dir and same_heading:
            tot_cm = prev_cm + cur_cm
            prev["cm"] = round(tot_cm, 1)
            prev["yaw"] = round(wrap_angle_180(float(prev["yaw"]) + yaw_diff * (cur_cm / tot_cm)), 2)
        else:
            merged.append(seg)
    return merged


def infer_turn_side(from_yaw: float, to_yaw: float) -> str:
    diff = wrap_angle_180(to_yaw - from_yaw)
    if diff > 8.0:
        return "L"
    if diff < -8.0:
        return "R"
    return "CENTER"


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
        spot_yaw=None,
        turn_side=None,
    ):
        with self.lock:
            ft, tt = int(from_tag), int(to_tag)
            clean_segs = simplify_segments(segments)
            spot = wrap_angle_180(end_yaw if spot_yaw is None else spot_yaw)
            last_seg_yaw = float(clean_segs[-1]["yaw"]) if clean_segs else float(start_yaw)
            final_turn_deg = wrap_angle_180(spot - last_seg_yaw)
            net_turn_deg = wrap_angle_180(spot - start_yaw)
            side = turn_side or (
                infer_turn_side(last_seg_yaw, spot)
                if abs(final_turn_deg) > 8.0
                else infer_turn_side(start_yaw, spot)
            )
            self.edges = [
                e for e in self.edges if not (e["from_tag"] == ft and e["to_tag"] == tt)
            ]
            self.edges.append(
                {
                    "from_tag": ft,
                    "to_tag": tt,
                    "start_yaw": round(wrap_angle_180(start_yaw), 2),
                    "dock_facing_yaw": round(wrap_angle_180(start_yaw), 2),
                    "spot_yaw": round(spot, 2),
                    "end_yaw": round(wrap_angle_180(end_yaw), 2),
                    "turn_side": side,
                    "net_turn_deg": round(net_turn_deg, 2),
                    "segments": clean_segs,
                    "auto_reverse": False,
                }
            )
            if create_reverse and ft != tt:
                has_manual_reverse = any(
                    e["from_tag"] == tt and e["to_tag"] == ft and not e.get("auto_reverse", False)
                    for e in self.edges
                )
                if not has_manual_reverse:
                    rev_segs = simplify_segments(self._reverse_segments(clean_segs))
                    rev_start = wrap_angle_180(end_yaw + 180.0)
                    rev_spot = wrap_angle_180(start_yaw)
                    rev_last = float(rev_segs[-1]["yaw"]) if rev_segs else rev_start
                    rev_turn_deg = wrap_angle_180(rev_spot - rev_last)
                    self.edges = [
                        e for e in self.edges if not (e["from_tag"] == tt and e["to_tag"] == ft)
                    ]
                    self.edges.append(
                        {
                            "from_tag": tt,
                            "to_tag": ft,
                            "start_yaw": round(rev_start, 2),
                            "dock_facing_yaw": round(wrap_angle_180(end_yaw), 2),
                            "spot_yaw": round(rev_spot, 2),
                            "end_yaw": round(wrap_angle_180(start_yaw), 2),
                            "turn_side": infer_turn_side(rev_last, rev_spot),
                            "net_turn_deg": round(rev_turn_deg, 2),
                            "segments": rev_segs,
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
                    "turn_side": e.get("turn_side", "CENTER"),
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
        self.spot_yaw = None
        self.segments = []
        self.total_cm = 0.0
        self._last_l = None
        self._last_r = None
        self._last_yaw = None
        self._seg_cm = 0.0
        self._seg_yaw = 0.0
        self._seg_dir = 1
        self._last_move_dir = 0
        self._last_move_time = 0.0

    def start(self, from_tag: int, start_yaw: float, left_ticks, right_ticks):
        with self.lock:
            self.active = True
            self.paused = False
            self.from_tag = int(from_tag)
            self.start_yaw = wrap_angle_180(start_yaw)
            self.spot_yaw = None
            self.segments = []
            self.total_cm = 0.0
            self._last_l = left_ticks
            self._last_r = right_ticks
            self._last_yaw = self.start_yaw
            self._seg_cm = 0.0
            self._seg_yaw = self.start_yaw
            self._seg_dir = 1
            self._last_move_dir = 0
            self._last_move_time = 0.0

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
            if not self.active or self.paused or left_ticks is None or right_ticks is None:
                return
            yaw = wrap_angle_180(yaw_deg) if yaw_deg is not None else (
                self._last_yaw if self._last_yaw is not None else self.start_yaw
            )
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

            now = time.monotonic()
            eff_dir = drive_dir
            if eff_dir != 0:
                self._last_move_dir = eff_dir
                self._last_move_time = now
            elif (
                self._last_move_dir != 0
                and (now - self._last_move_time) <= 0.30
                and abs(wrap_angle_180(yaw - self._seg_yaw)) < 5.0
            ):
                eff_dir = self._last_move_dir

            if eff_dir == 0:
                if self._seg_cm >= SEG_FLUSH_MIN_CM and abs(wrap_angle_180(yaw - self._seg_yaw)) >= SEG_MIN_YAW_DEG:
                    self._flush_segment(self._seg_yaw)
                    self._seg_yaw = yaw
                elif self._seg_cm < SEG_FLUSH_MIN_CM:
                    self._seg_yaw = yaw
                return

            step_cm = ((dl + dr) * 0.5) * CM_PER_TICK
            if step_cm <= 0.0:
                return

            if self._seg_cm > 0.0 and eff_dir != self._seg_dir:
                self._flush_segment(self._seg_yaw)
                self._seg_yaw = yaw

            self._seg_dir = eff_dir
            self._seg_cm += step_cm
            self.total_cm += step_cm

            yaw_delta = abs(wrap_angle_180(yaw - self._seg_yaw))
            if self._seg_cm >= SEG_MIN_DIST_CM or yaw_delta >= SEG_MIN_YAW_DEG:
                self._flush_segment(yaw)
                self._seg_yaw = yaw

    def pause(self, spot_yaw=None):
        """Stop collecting when auto-docking starts while keeping recorded segments."""
        with self.lock:
            if not self.active or self.paused:
                return
            heading = self._last_yaw if self._last_yaw is not None else self.start_yaw
            self._flush_segment(heading)
            self.spot_yaw = wrap_angle_180(spot_yaw) if spot_yaw is not None else heading
            self.paused = True

    def finish(self, end_yaw: float):
        with self.lock:
            if not self.active:
                return None
            if not self.paused:
                heading = self._last_yaw if self._last_yaw is not None else end_yaw
                self._flush_segment(heading)
            clean_segs = simplify_segments(self.segments)
            spot = self.spot_yaw if self.spot_yaw is not None else wrap_angle_180(end_yaw)
            result = {
                "from_tag": self.from_tag,
                "start_yaw": self.start_yaw,
                "spot_yaw": spot,
                "end_yaw": wrap_angle_180(end_yaw),
                "segments": clean_segs,
            }
            self.active = False
            self.paused = False
            return result

    def cancel(self):
        with self.lock:
            self.active = False
            self.paused = False
            self.spot_yaw = None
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
