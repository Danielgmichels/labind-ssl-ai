import csv
import datetime
import json
import math
import os
import platform
import subprocess
from typing import Any, Dict, List, Optional


CYCLE_COLUMNS = [
    "cycle_idx",
    "timestamp_s",
    "referee_cmd",
    "perception_ms",
    "maestro_ms",
    "bt_utility_ms",
    "navigation_ms",
    "navigation_max_robot_ms",
    "comm_ms",
    "total_cycle_ms",
    "active_robots",
    "ball_x",
    "ball_y",
    "carrier_id",
    "carrier_team",
    "role_switches",
    "min_support_opp_dist_m",
    "max_support_pass_score",
    "open_pass_available",
    "min_inter_robot_dist_m",
    "area_invasion_flag",
]

EVENT_COLUMNS = [
    "timestamp_s",
    "cycle_idx",
    "event_type",
    "actor_id",
    "target_id",
    "score_value",
    "duration_s",
    "metadata_json",
]


def _get_git_info() -> Dict[str, str]:
    info = {"git_commit_hash": "unknown", "git_branch": "unknown"}
    try:
        info["git_commit_hash"] = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], stderr=subprocess.DEVNULL, text=True
        ).strip()
        info["git_branch"] = subprocess.check_output(
            ["git", "rev-parse", "--abbrev-ref", "HEAD"], stderr=subprocess.DEVNULL, text=True
        ).strip()
    except Exception:
        pass
    return info


def _get_cpu_model() -> str:
    try:
        with open("/proc/cpuinfo", "r", encoding="utf-8") as f:
            for line in f:
                if line.startswith("model name"):
                    return line.split(":", 1)[1].strip()
    except Exception:
        pass
    return platform.processor() or "unknown"


def _get_total_ram_gb() -> float:
    try:
        with open("/proc/meminfo", "r", encoding="utf-8") as f:
            for line in f:
                if line.startswith("MemTotal:"):
                    kb = int(line.split()[1])
                    return round(kb / (1024.0 * 1024.0), 2)
    except Exception:
        pass
    return 0.0


class MatchTelemetryLogger:
    """
    Buffered 60 Hz cycle and tactical event logger.
    Buffers rows in memory and flushes every `flush_every` rows and on `close()`.
    """

    def __init__(
        self,
        log_dir: str,
        run_id: str,
        metadata: Optional[Dict[str, Any]] = None,
        flush_every: int = 1200,
    ):
        self.log_dir = log_dir
        self.run_id = run_id
        self.flush_every = max(1, int(flush_every))

        os.makedirs(self.log_dir, exist_ok=True)
        self.cycles_path = os.path.join(self.log_dir, f"cycles_{self.run_id}.csv")
        self.events_path = os.path.join(self.log_dir, f"events_{self.run_id}.csv")
        self.metadata_path = os.path.join(self.log_dir, f"metadata_{self.run_id}.json")

        self._cycle_buffer: List[List[Any]] = []
        self._event_buffer: List[List[Any]] = []
        self._closed = False

        self._write_metadata(metadata or {})
        self._init_csv(self.cycles_path, CYCLE_COLUMNS)
        self._init_csv(self.events_path, EVENT_COLUMNS)

    def _write_metadata(self, extra_metadata: Dict[str, Any]) -> None:
        git_info = _get_git_info()
        payload = {
            "run_id": self.run_id,
            "timestamp_iso": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "git_commit_hash": git_info["git_commit_hash"],
            "git_branch": git_info["git_branch"],
            "cpu_model": _get_cpu_model(),
            "cpu_cores": os.cpu_count() or 0,
            "ram_total_gb": _get_total_ram_gb(),
            "os": platform.platform(),
            "python_version": platform.python_version(),
        }
        payload.update(extra_metadata)
        with open(self.metadata_path, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2, sort_keys=True)

    @staticmethod
    def _init_csv(path: str, columns: List[str]) -> None:
        with open(path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(columns)

    def log_cycle(self, row: Dict[str, Any]) -> None:
        self._cycle_buffer.append([row.get(col, "") for col in CYCLE_COLUMNS])
        if len(self._cycle_buffer) >= self.flush_every:
            self.flush_cycles()

    def log_event(
        self,
        event_type: str,
        timestamp_s: float,
        cycle_idx: int,
        actor_id: int = -1,
        target_id: int = -1,
        score_value: float = 0.0,
        duration_s: float = 0.0,
        metadata: Optional[Dict[str, Any]] = None,
    ) -> None:
        meta_str = json.dumps(metadata or {}, separators=(",", ":"))
        self._event_buffer.append([
            round(float(timestamp_s), 6),
            int(cycle_idx),
            event_type,
            int(actor_id),
            int(target_id),
            round(float(score_value), 4),
            round(float(duration_s), 4),
            meta_str,
        ])
        if len(self._event_buffer) >= self.flush_every:
            self.flush_events()

    def flush_cycles(self) -> None:
        if not self._cycle_buffer:
            return
        with open(self.cycles_path, "a", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerows(self._cycle_buffer)
        self._cycle_buffer.clear()

    def flush_events(self) -> None:
        if not self._event_buffer:
            return
        with open(self.events_path, "a", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerows(self._event_buffer)
        self._event_buffer.clear()

    def flush(self) -> None:
        self.flush_cycles()
        self.flush_events()

    def close(self) -> None:
        if not self._closed:
            self.flush()
            self._closed = True


class TacticalEventTracker:
    """
    Computes per-cycle tactical metrics (possession, collisions, area invasion,
    role switches, support spacing) and emits discrete tactical events.
    """

    POSSESSION_RADIUS_M = 0.22
    DRIBBLE_TOLERANCE_S = 0.30
    PASS_TIMEOUT_S = 2.50
    COLLISION_DIST_M = 0.185
    COLLISION_DEBOUNCE_S = 0.50

    def __init__(self, logger: MatchTelemetryLogger, is_yellow: bool):
        self.logger = logger
        self.is_yellow = is_yellow

        self.prev_roles: Dict[int, str] = {}
        self.last_collision_ts: float = -10.0
        self.prev_area_invasion: int = 0

        # Possession state
        self.in_possession: bool = False
        self.possession_start_ts: float = 0.0
        self.last_our_possession_ts: float = 0.0
        self.possession_actor_id: int = -1

        # Pass state
        self.last_seen_pass_time: float = 0.0
        self.pending_pass: Optional[Dict[str, Any]] = None

        # Shot state
        self.last_shot_ts: float = -10.0

        # Score state
        self.last_yellow_score: Optional[int] = None
        self.last_blue_score: Optional[int] = None

    @staticmethod
    def _robot_xy(r: Any):
        if hasattr(r, "pos"):
            return float(r.pos.x), float(r.pos.y)
        return float(r.x), float(r.y)

    def detect_carrier(self, ball_pos: Any, team_robots: List[Any], enemies: List[Any]):
        if ball_pos is None:
            return -1, "NONE"
        bx, by = float(ball_pos.x), float(ball_pos.y)
        best_dist = self.POSSESSION_RADIUS_M
        best_id = -1
        best_team = "NONE"

        for r in team_robots:
            rx, ry = self._robot_xy(r)
            d = math.hypot(rx - bx, ry - by)
            if d < best_dist:
                best_dist = d
                best_id = int(getattr(r, "id", -1))
                best_team = "OURS"

        for r in enemies:
            rx, ry = self._robot_xy(r)
            d = math.hypot(rx - bx, ry - by)
            if d < best_dist:
                best_dist = d
                best_id = int(getattr(r, "id", -1))
                best_team = "THEIRS"

        return best_id, best_team

    def compute_min_inter_robot_dist(self, team_robots: List[Any], enemies: List[Any]) -> float:
        min_d = float("inf")
        n_team = len(team_robots)
        for i in range(n_team):
            x1, y1 = self._robot_xy(team_robots[i])
            for j in range(i + 1, n_team):
                x2, y2 = self._robot_xy(team_robots[j])
                d = math.hypot(x1 - x2, y1 - y2)
                if d < min_d:
                    min_d = d
            for opp in enemies:
                x2, y2 = self._robot_xy(opp)
                d = math.hypot(x1 - x2, y1 - y2)
                if d < min_d:
                    min_d = d
        return min_d if min_d < float("inf") else -1.0

    def compute_min_support_opp_dist(
        self, roles: Dict[int, str], team_robots: List[Any], enemies: List[Any]
    ) -> float:
        if not enemies:
            return -1.0
        support_roles = {"ATACANTE_APOIO_ESQ", "ATACANTE_APOIO_DIR"}
        min_d = float("inf")
        for r in team_robots:
            r_id = getattr(r, "id", -1)
            if roles.get(r_id) in support_roles:
                rx, ry = self._robot_xy(r)
                for opp in enemies:
                    ox, oy = self._robot_xy(opp)
                    d = math.hypot(rx - ox, ry - oy)
                    if d < min_d:
                        min_d = d
        return min_d if min_d < float("inf") else -1.0

    def compute_area_invasion(self, roles: Dict[int, str], team_robots: List[Any]) -> int:
        for r in team_robots:
            r_id = getattr(r, "id", -1)
            if roles.get(r_id) == "GOLEIRO":
                continue
            rx, ry = self._robot_xy(r)
            if abs(rx) > 4.2 and abs(ry) < 1.8:
                return 1
        return 0

    def compute_role_switches(self, roles: Dict[int, str]) -> int:
        switches = 0
        for r_id, role in roles.items():
            if r_id in self.prev_roles and self.prev_roles[r_id] != role:
                switches += 1
        self.prev_roles = dict(roles)
        return switches

    def update_events(
        self,
        cycle_idx: int,
        timestamp_s: float,
        carrier_id: int,
        carrier_team: str,
        min_inter_robot_dist_m: float,
        area_invasion_flag: int,
        bb_last_pass_time: float,
        bb_last_passer_id: int,
        bb_pass_target_robot: int,
        max_support_pass_score: float,
        shot_taken_score: Optional[float] = None,
        shot_actor_id: int = -1,
        referee_state: Optional[Dict[str, Any]] = None,
    ) -> None:
        # 1. Collision debounce
        if 0.0 <= min_inter_robot_dist_m < self.COLLISION_DIST_M:
            if (timestamp_s - self.last_collision_ts) >= self.COLLISION_DEBOUNCE_S:
                self.last_collision_ts = timestamp_s
                self.logger.log_event(
                    "COLLISION", timestamp_s, cycle_idx,
                    score_value=min_inter_robot_dist_m,
                )

        # 2. Area invasion rising edge
        if area_invasion_flag == 1 and self.prev_area_invasion == 0:
            self.logger.log_event("AREA_INVASION", timestamp_s, cycle_idx)
        self.prev_area_invasion = area_invasion_flag

        # 3. Possession tracking with dribble tolerance <= 0.30s
        if carrier_team == "OURS":
            if not self.in_possession:
                self.in_possession = True
                self.possession_start_ts = timestamp_s
            self.last_our_possession_ts = timestamp_s
            self.possession_actor_id = carrier_id
        elif self.in_possession:
            if (timestamp_s - self.last_our_possession_ts) > self.DRIBBLE_TOLERANCE_S or carrier_team == "THEIRS":
                duration = max(0.0, self.last_our_possession_ts - self.possession_start_ts)
                self.logger.log_event(
                    "POSSESSION_END", timestamp_s, cycle_idx,
                    actor_id=self.possession_actor_id,
                    duration_s=duration,
                )
                self.in_possession = False
                self.possession_actor_id = -1

        # 4. Pass attempt / complete / intercepted
        if bb_last_pass_time > self.last_seen_pass_time and bb_last_pass_time > 0.0:
            self.last_seen_pass_time = bb_last_pass_time
            self.pending_pass = {
                "start_ts": timestamp_s,
                "passer_id": bb_last_passer_id if bb_last_passer_id is not None else -1,
                "target_id": bb_pass_target_robot if bb_pass_target_robot is not None else -1,
                "score": max_support_pass_score,
            }
            self.logger.log_event(
                "PASS_ATTEMPT", timestamp_s, cycle_idx,
                actor_id=self.pending_pass["passer_id"],
                target_id=self.pending_pass["target_id"],
                score_value=max_support_pass_score,
            )

        if self.pending_pass is not None:
            elapsed_pass = timestamp_s - self.pending_pass["start_ts"]
            if carrier_team == "OURS" and carrier_id != self.pending_pass["passer_id"]:
                self.logger.log_event(
                    "PASS_COMPLETE", timestamp_s, cycle_idx,
                    actor_id=self.pending_pass["passer_id"],
                    target_id=carrier_id,
                    score_value=self.pending_pass["score"],
                    duration_s=elapsed_pass,
                )
                self.pending_pass = None
            elif carrier_team == "THEIRS" or elapsed_pass > self.PASS_TIMEOUT_S:
                self.logger.log_event(
                    "PASS_INTERCEPTED", timestamp_s, cycle_idx,
                    actor_id=self.pending_pass["passer_id"],
                    target_id=self.pending_pass["target_id"],
                    score_value=self.pending_pass["score"],
                    duration_s=elapsed_pass,
                )
                self.pending_pass = None

        # 5. Shot taken
        if shot_taken_score is not None and (timestamp_s - self.last_shot_ts) > 0.40:
            self.last_shot_ts = timestamp_s
            self.logger.log_event(
                "SHOT_TAKEN", timestamp_s, cycle_idx,
                actor_id=shot_actor_id,
                score_value=shot_taken_score,
                metadata={"open_window": shot_taken_score >= 0.58},
            )

        # 6. Goals from RefereeState
        if referee_state is not None:
            y_score = referee_state.get("yellow_score")
            b_score = referee_state.get("blue_score")
            if y_score is not None and b_score is not None:
                if self.last_yellow_score is not None and self.last_blue_score is not None:
                    y_diff = y_score - self.last_yellow_score
                    b_diff = b_score - self.last_blue_score
                    our_diff = y_diff if self.is_yellow else b_diff
                    opp_diff = b_diff if self.is_yellow else y_diff
                    if our_diff > 0:
                        self.logger.log_event("GOAL_FOR", timestamp_s, cycle_idx)
                    if opp_diff > 0:
                        self.logger.log_event("GOAL_AGAINST", timestamp_s, cycle_idx)
                self.last_yellow_score = y_score
                self.last_blue_score = b_score
