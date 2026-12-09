import argparse
import base64
import json
import math
import os
import random
import socket
import struct
import subprocess
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from benchmarks.runner import reset_field
from communication.RefereeClient import RefereeClient
from communication.VisionClient import VisionClient


# Standard 11v11 kickoff formation (SSL Div A coordinates in meters)
_BASE_FORMATION_LEFT = [
    (0, -5.6, 0.0, 0.0),    # Goalkeeper
    (1, -0.75, 0.0, 0.0),   # Striker near center circle
    (2, -1.8, 1.8, 0.0),    # Support Left
    (3, -1.8, -1.8, 0.0),   # Support Right
    (4, -2.5, 0.0, 0.0),    # Attacking Midfielder
    (5, -3.2, 2.5, 0.0),    # Left Wing
    (6, -3.2, -2.5, 0.0),   # Right Wing
    (7, -3.5, 0.0, 0.0),    # Center Midfielder
    (8, -4.0, 0.8, 0.0),    # Defensive Midfielder
    (9, -4.3, 1.5, 0.0),    # Defender Block
    (10, -4.3, -1.5, 0.0),  # Defender Mark
]


def build_kickoff_formation() -> Tuple[
    List[Tuple[int, float, float, float]],
    List[Tuple[int, float, float, float]],
]:
    """Return symmetric 11v11 kickoff formations (blue on -x, yellow on +x)."""
    blue = list(_BASE_FORMATION_LEFT)
    yellow = [(rid, -x, -y, 3.14159) for (rid, x, y, _) in _BASE_FORMATION_LEFT]
    return yellow, blue


def build_exp2a_dispute_formation(seed: int, team: str = "blue") -> Tuple[
    Tuple[float, float],
    List[Tuple[int, float, float, float]],
    List[Tuple[int, float, float, float]],
]:
    """
    Build a controlled ball-dispute scenario for Experiment 2A (Maestro hysteresis),
    positioning two allied attackers near a contested ball with supporting teammates.
    """
    rng = random.Random(1000 + seed)
    sign = 1.0 if team == "blue" else -1.0
    bx = sign * rng.uniform(0.2, 1.5)
    by = rng.uniform(-1.5, 1.5)

    yellow, blue = build_kickoff_formation()
    ours = yellow if team == "yellow" else blue
    yaw_ours = 0.0 if sign > 0 else 3.14159

    # Place two allied robots equidistantly contesting the ball + support in midfield
    d_offset = rng.uniform(0.35, 0.55)
    ours[1] = (1, bx - sign * d_offset, by + 0.15, yaw_ours)
    ours[2] = (2, bx - sign * d_offset, by - 0.15, yaw_ours)
    ours[3] = (3, bx - sign * 1.2, max(-3.0, min(3.0, by - 1.2)), yaw_ours)
    ours[4] = (4, bx - sign * 1.2, max(-3.0, min(3.0, by + 1.2)), yaw_ours)
    return (bx, by), yellow, blue


def build_exp2b_offensive_formation(seed: int, team: str = "blue") -> Tuple[
    Tuple[float, float],
    List[Tuple[int, float, float, float]],
    List[Tuple[int, float, float, float]],
]:
    """
    Build a controlled offensive scenario for Experiment 2B (Free-Space Positioning),
    placing our attacker in possession in the attacking half against marked defenders.
    """
    rng = random.Random(2000 + seed)
    sign = 1.0 if team == "blue" else -1.0
    bx = sign * rng.uniform(1.5, 2.8)
    by = rng.uniform(-1.2, 1.2)

    yellow, blue = build_kickoff_formation()
    ours = yellow if team == "yellow" else blue
    opps = blue if team == "yellow" else yellow

    yaw_ours = 0.0 if sign > 0 else 3.14159
    yaw_opps = 3.14159 if sign > 0 else 0.0

    # Attacker with ball + support wings + attacking midfielders in offensive half
    ours[1] = (1, bx - sign * 0.15, by, yaw_ours)
    ours[2] = (2, bx + sign * 1.2, 2.0, yaw_ours)
    ours[3] = (3, bx + sign * 1.2, -2.0, yaw_ours)
    ours[4] = (4, bx - sign * 0.8, 0.0, yaw_ours)
    ours[5] = (5, sign * 0.6, 2.5, yaw_ours)
    ours[6] = (6, sign * 0.6, -2.5, yaw_ours)
    ours[7] = (7, sign * 0.2, 0.0, yaw_ours)

    # Opponents marking lanes in defensive half
    opps[1] = (1, bx + sign * 1.0, by + rng.uniform(-0.3, 0.3), yaw_opps)
    opps[2] = (2, bx + sign * 1.6, 1.5, yaw_opps)
    opps[3] = (3, bx + sign * 1.6, -1.5, yaw_opps)

    return (bx, by), yellow, blue


def build_run_command(
    python_exe: str,
    team: str,
    ablation: str,
    log_dir: str,
    run_id: str,
    duration_s: float = 0.0,
    max_cycles: int = 0,
    no_hysteresis: bool = False,
    no_pass_transfer: bool = False,
    no_free_space: bool = False,
    quiet: bool = True,
) -> List[str]:
    """Build the subprocess command list for `main.py`."""
    cmd = [
        python_exe,
        os.path.join(PROJECT_ROOT, "main.py"),
        "--team", team,
        "--ablation", ablation,
        "--log-dir", log_dir,
        "--run-id", run_id,
    ]
    if duration_s > 0.0:
        cmd.extend(["--duration-s", str(duration_s)])
    if max_cycles > 0:
        cmd.extend(["--max-cycles", str(max_cycles)])
    if no_hysteresis:
        cmd.append("--no-hysteresis")
    if no_pass_transfer:
        cmd.append("--no-pass-transfer")
    if no_free_space:
        cmd.append("--no-free-space")
    if quiet:
        cmd.append("--quiet")
    return cmd


def _encode_ws_text_frame(text: str) -> bytes:
    """Encode a client-masked RFC 6455 WebSocket text frame."""
    payload = text.encode("utf-8")
    length = len(payload)
    mask_key = os.urandom(4)
    header = bytearray([0x81])
    if length < 126:
        header.append(0x80 | length)
    elif length < 65536:
        header.append(0x80 | 126)
        header.extend(struct.pack("!H", length))
    else:
        header.append(0x80 | 127)
        header.extend(struct.pack("!Q", length))
    header.extend(mask_key)
    masked = bytes(b ^ mask_key[i % 4] for i, b in enumerate(payload))
    return bytes(header) + masked


def build_gc_reset_messages() -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """Return (pre_kickoff_messages, start_message) for ssl-game-controller /api/control."""
    pre = [
        {"resetMatch": True},
        {"change": {"origin": "UI", "updateConfigChange": {"matchType": "FRIENDLY"}}},
        {"change": {"origin": "UI", "changeStageChange": {"newStage": "NORMAL_FIRST_HALF"}}},
        {"change": {"origin": "UI", "newCommandChange": {"command": {"type": "STOP", "forTeam": "UNKNOWN"}}}},
    ]
    start = {
        "change": {
            "origin": "UI",
            "newCommandChange": {"command": {"type": "FORCE_START", "forTeam": "UNKNOWN"}},
        }
    }
    return pre, start


def compute_neutral_drop_position(bx: float, by: float) -> Tuple[float, float]:
    """Compute a fair neutral lateral drop 1.0 m away from contested dribblers."""
    drop_x = max(-4.5, min(4.5, float(bx)))
    raw_y = float(by) - 1.0 if by > 0.0 else float(by) + 1.0
    drop_y = max(-3.2, min(3.2, raw_y))
    return round(drop_x, 3), round(drop_y, 3)


class MatchMonitor:
    """
    Background monitor during a run that:
    1. Restores FRIENDLY mode, resets positions, and sends FORCE_START after a goal.
    2. Drops the ball neutrally if >=2 robots trap it motionless for >=4.0 s.
    """

    STUCK_DIST_M = 0.12
    STUCK_DURATION_S = 4.0
    ROBOT_CONTEST_RADIUS_M = 0.30

    def __init__(
        self,
        ball: Tuple[float, float],
        robots_yellow: List[Tuple[int, float, float, float]],
        robots_blue: List[Tuple[int, float, float, float]],
        grsim_ip: str,
        grsim_port: int,
        gc_host: str,
        gc_port: int,
        gc_reset: bool,
    ):
        self.ball = ball
        self.robots_yellow = robots_yellow
        self.robots_blue = robots_blue
        self.grsim_ip = grsim_ip
        self.grsim_port = grsim_port
        self.gc_host = gc_host
        self.gc_port = gc_port
        self.gc_reset = gc_reset

        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _run_loop(self) -> None:
        try:
            vision = VisionClient(port=5558)
            referee = RefereeClient(ip="224.5.23.1", port=10003)
        except Exception as exc:
            print(f"[MatchMonitor] Warning: failed to initialize Vision/Referee sockets ({exc})")
            return

        last_total_score: Optional[int] = None
        last_cmd = "STOP"
        anchor_ball: Optional[Tuple[float, float]] = None
        anchor_ts = time.monotonic()

        while not self._stop_event.is_set():
            now = time.monotonic()

            ref_state = referee.get_latest_state()
            if ref_state is not None:
                last_cmd = ref_state.get("command", last_cmd)
                total_score = int(ref_state.get("yellow_score", 0)) + int(ref_state.get("blue_score", 0))
                if last_total_score is not None and total_score > last_total_score:
                    print("[MatchMonitor] Goal detected! Restoring FRIENDLY, resetting positions, and resuming...")
                    if self.gc_reset:
                        send_gc_ws_messages(self.gc_host, self.gc_port, [
                            {"change": {"origin": "UI", "updateConfigChange": {"matchType": "FRIENDLY"}}},
                            {"change": {"origin": "UI", "newCommandChange": {"command": {"type": "STOP", "forTeam": "UNKNOWN"}}}},
                        ])
                    reset_field(
                        ball=self.ball,
                        ball_vel=(0.0, 0.0),
                        robots_yellow=self.robots_yellow,
                        robots_blue=self.robots_blue,
                        ip=self.grsim_ip,
                        port=self.grsim_port,
                    )
                    time.sleep(0.5)
                    if self.gc_reset:
                        send_gc_ws_messages(self.gc_host, self.gc_port, [
                            {"change": {"origin": "UI", "newCommandChange": {"command": {"type": "FORCE_START", "forTeam": "UNKNOWN"}}}},
                        ])
                    anchor_ball = None
                    anchor_ts = time.monotonic()
                last_total_score = total_score

            vis_state = vision.get_latest_state()
            if vis_state is not None and hasattr(vis_state, "last_seen_world"):
                world_msg = vis_state.last_seen_world
                ball_msg = getattr(world_msg, "ball", None)
                if ball_msg is not None and getattr(ball_msg, "has_ball", True):
                    bx = float(ball_msg.pos.x)
                    by = float(ball_msg.pos.y)
                    if last_cmd in ("NORMAL_START", "FORCE_START"):
                        if anchor_ball is None or math.hypot(bx - anchor_ball[0], by - anchor_ball[1]) >= self.STUCK_DIST_M:
                            anchor_ball = (bx, by)
                            anchor_ts = now
                        elif (now - anchor_ts) >= self.STUCK_DURATION_S:
                            near_count = 0
                            for team_attr in ("yellow_robots", "blue_robots"):
                                for r in getattr(world_msg, team_attr, []):
                                    if math.hypot(float(r.pos.x) - bx, float(r.pos.y) - by) < self.ROBOT_CONTEST_RADIUS_M:
                                        near_count += 1
                            if near_count >= 2:
                                drop_pos = compute_neutral_drop_position(bx, by)
                                print(f"[MatchMonitor] Ball stuck {self.STUCK_DURATION_S:.1f}s ({near_count} robots) -> neutral drop at {drop_pos}")
                                reset_field(ball=drop_pos, ball_vel=(0.0, 0.0), ip=self.grsim_ip, port=self.grsim_port)
                                anchor_ball = None
                                anchor_ts = now
                    else:
                        anchor_ball = None
                        anchor_ts = now

            self._stop_event.wait(0.1)


def send_gc_ws_messages(
    host: str,
    port: int,
    messages: List[Dict[str, Any]],
    path: str = "/api/control",
    timeout: float = 2.0,
) -> bool:
    """Send JSON control messages to ssl-game-controller over WebSocket."""
    try:
        sock = socket.create_connection((host, port), timeout=timeout)
    except OSError as exc:
        print(f"[Orchestrator] Warning: could not connect to Game Controller at {host}:{port} ({exc})")
        return False

    try:
        ws_key = base64.b64encode(os.urandom(16)).decode("ascii")
        handshake = (
            f"GET {path} HTTP/1.1\r\n"
            f"Host: {host}:{port}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {ws_key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n\r\n"
        )
        sock.sendall(handshake.encode("ascii"))
        resp = b""
        while b"\r\n\r\n" not in resp:
            chunk = sock.recv(4096)
            if not chunk:
                break
            resp += chunk
        if b"101 " not in resp:
            print(f"[Orchestrator] Warning: Game Controller WebSocket handshake failed on {host}:{port}")
            return False

        for msg in messages:
            sock.sendall(_encode_ws_text_frame(json.dumps(msg)))
            time.sleep(0.15)
        return True
    finally:
        sock.close()


def _execute_run(
    cmd: List[str],
    ball: Tuple[float, float],
    robots_yellow: List[Tuple[int, float, float, float]],
    robots_blue: List[Tuple[int, float, float, float]],
    grsim_ip: str,
    grsim_port: int,
    dry_run: bool,
    gc_host: str = "127.0.0.1",
    gc_port: int = 8081,
    gc_reset: bool = True,
    settle_s: float = 1.0,
) -> int:
    """Reset the Game Controller match, reset grSim positions, and execute `main.py`."""
    print(f"[Orchestrator] Running: {' '.join(cmd)}")
    if dry_run:
        if gc_reset:
            print(f"[Orchestrator] (dry-run) Would reset Game Controller match at {gc_host}:{gc_port} (FORCE_START)")
        print(f"[Orchestrator] (dry-run) Would reset_field ball={ball} on {grsim_ip}:{grsim_port}")
        return 0

    pre_msgs, start_msg = build_gc_reset_messages()
    if gc_reset:
        send_gc_ws_messages(gc_host, gc_port, pre_msgs)

    reset_field(
        ball=ball,
        ball_vel=(0.0, 0.0),
        robots_yellow=robots_yellow,
        robots_blue=robots_blue,
        ip=grsim_ip,
        port=grsim_port,
    )

    monitor = MatchMonitor(
        ball=ball,
        robots_yellow=robots_yellow,
        robots_blue=robots_blue,
        grsim_ip=grsim_ip,
        grsim_port=grsim_port,
        gc_host=gc_host,
        gc_port=gc_port,
        gc_reset=gc_reset,
    )
    monitor.start()
    proc = subprocess.Popen(cmd, cwd=PROJECT_ROOT)
    if settle_s > 0:
        time.sleep(settle_s)
    if gc_reset:
        send_gc_ws_messages(gc_host, gc_port, [start_msg])
    try:
        return proc.wait()
    except KeyboardInterrupt:
        proc.terminate()
        proc.wait(timeout=5)
        raise
    finally:
        monitor.stop()


def run_experiment_1(args) -> None:
    """Experiment 1: 11v11 ablation halves (V1, V2, V2B, V3) alternating yellow/blue."""
    variants = args.variants or ["V1", "V2", "V2B", "V3"]
    n_runs = args.n_runs if args.n_runs is not None else 10
    duration_s = args.duration_s if args.duration_s is not None else 300.0
    log_dir = os.path.join(args.output_dir, "exp1")
    yellow, blue = build_kickoff_formation()

    for variant in variants:
        for i in range(n_runs):
            team = args.team
            run_id = f"exp1_{variant}_{team}_r{i + 1:02d}"
            cmd = build_run_command(
                python_exe=args.python,
                team=team,
                ablation=variant,
                log_dir=log_dir,
                run_id=run_id,
                duration_s=duration_s,
                quiet=True,
            )
            _execute_run(
                cmd, (0.0, 0.0), yellow, blue, args.grsim_ip, args.grsim_port, args.dry_run,
                gc_host=args.gc_host, gc_port=args.gc_port, gc_reset=not args.no_gc_reset,
            )


def run_experiment_2(args) -> None:
    """Experiment 2A (Maestro hysteresis) and 2B (Free-Space Positioning)."""
    n_runs = args.n_runs if args.n_runs is not None else 10
    duration_s = args.duration_s if args.duration_s is not None else 120.0
    sub = args.only_sub or "both"

    if sub in ("2a", "both"):
        log_dir_2a = os.path.join(args.output_dir, "exp2a")
        for mode, no_hyst, no_pt in [("maestro_on", False, False), ("maestro_off", True, True)]:
            for i in range(n_runs):
                team = args.team
                ball, yellow, blue = build_exp2a_dispute_formation(seed=i, team=team)
                run_id = f"exp2a_{mode}_{team}_r{i + 1:02d}"
                cmd = build_run_command(
                    python_exe=args.python,
                    team=team,
                    ablation="V3",
                    log_dir=log_dir_2a,
                    run_id=run_id,
                    duration_s=duration_s,
                    no_hysteresis=no_hyst,
                    no_pass_transfer=no_pt,
                    quiet=True,
                )
                _execute_run(
                    cmd, ball, yellow, blue, args.grsim_ip, args.grsim_port, args.dry_run,
                    gc_host=args.gc_host, gc_port=args.gc_port, gc_reset=not args.no_gc_reset,
                )

    if sub in ("2b", "both"):
        log_dir_2b = os.path.join(args.output_dir, "exp2b")
        for mode, no_fs in [("freespace_on", False), ("freespace_off", True)]:
            for i in range(n_runs):
                team = args.team
                ball, yellow, blue = build_exp2b_offensive_formation(seed=i, team=team)
                run_id = f"exp2b_{mode}_{team}_r{i + 1:02d}"
                cmd = build_run_command(
                    python_exe=args.python,
                    team=team,
                    ablation="V3",
                    log_dir=log_dir_2b,
                    run_id=run_id,
                    duration_s=duration_s,
                    no_free_space=no_fs,
                    quiet=True,
                )
                _execute_run(
                    cmd, ball, yellow, blue, args.grsim_ip, args.grsim_port, args.dry_run,
                    gc_host=args.gc_host, gc_port=args.gc_port, gc_reset=not args.no_gc_reset,
                )


def run_experiment_3(args) -> None:
    """Experiment 3: 60 Hz real-time computational budget (>= 10,000 cycles, --quiet)."""
    n_runs = args.n_runs if args.n_runs is not None else 1
    max_cycles = args.max_cycles if args.max_cycles is not None else 12000
    log_dir = os.path.join(args.output_dir, "exp3")
    yellow, blue = build_kickoff_formation()

    for i in range(n_runs):
        team = args.team
        run_id = f"exp3_V3_latency_{team}_r{i + 1:02d}"
        cmd = build_run_command(
            python_exe=args.python,
            team=team,
            ablation="V3",
            log_dir=log_dir,
            run_id=run_id,
            max_cycles=max_cycles,
            quiet=True,
        )
        _execute_run(
            cmd, (0.0, 0.0), yellow, blue, args.grsim_ip, args.grsim_port, args.dry_run,
            gc_host=args.gc_host, gc_port=args.gc_port, gc_reset=not args.no_gc_reset,
        )


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Orchestrator for paper Experiments 1-3.")
    parser.add_argument("--exp", type=int, required=True, choices=[1, 2, 3], help="Experiment number (1, 2, or 3).")
    parser.add_argument("--team", default="blue", choices=["yellow", "blue"], help="Our team color (default: blue).")
    parser.add_argument("--output-dir", default=os.path.join("experiments", "data"), help="Root directory for telemetry logs.")
    parser.add_argument("--python", default=sys.executable, help="Python executable to run main.py.")
    parser.add_argument("--grsim-ip", default="127.0.0.1", help="grSim replacement IP.")
    parser.add_argument("--grsim-port", type=int, default=20011, help="grSim replacement port.")
    parser.add_argument("--gc-host", default="127.0.0.1", help="SSL Game Controller HTTP/WS host.")
    parser.add_argument("--gc-port", type=int, default=8081, help="SSL Game Controller HTTP/WS port.")
    parser.add_argument("--no-gc-reset", action="store_true", help="Skip resetting Game Controller match state.")
    parser.add_argument("--n-runs", type=int, default=None, help="Override number of runs/episodes per condition.")
    parser.add_argument("--duration-s", type=float, default=None, help="Override run duration in seconds (Exp 1 & 2).")
    parser.add_argument("--max-cycles", type=int, default=None, help="Override max cycles (Exp 3, default 12000).")
    parser.add_argument("--variants", nargs="+", choices=["V1", "V2", "V2B", "V3"], default=None, help="Subset of Exp 1 variants.")
    parser.add_argument("--only-sub", choices=["2a", "2b", "both"], default="both", help="Subset for Exp 2.")
    parser.add_argument("--dry-run", action="store_true", help="Print commands and formations without running grSim/main.py.")
    return parser


def main() -> None:
    parser = build_arg_parser()
    args = parser.parse_args()
    if args.exp == 1:
        run_experiment_1(args)
    elif args.exp == 2:
        run_experiment_2(args)
    elif args.exp == 3:
        run_experiment_3(args)


if __name__ == "__main__":
    main()
