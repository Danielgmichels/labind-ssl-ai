import argparse
import os
import random
import subprocess
import sys
import time
from typing import Dict, List, Optional, Tuple

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from benchmarks.runner import reset_field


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
    """Return symmetric 11v11 kickoff formations (yellow on -x, blue on +x)."""
    yellow = list(_BASE_FORMATION_LEFT)
    blue = [(rid, -x, -y, 3.14159) for (rid, x, y, _) in _BASE_FORMATION_LEFT]
    return yellow, blue


def build_exp2a_dispute_formation(seed: int, team: str = "yellow") -> Tuple[
    Tuple[float, float],
    List[Tuple[int, float, float, float]],
    List[Tuple[int, float, float, float]],
]:
    """
    Build a controlled ball-dispute scenario for Experiment 2A (Maestro hysteresis),
    positioning two allied attackers near a contested ball with supporting teammates.
    """
    rng = random.Random(1000 + seed)
    sign = 1.0 if team == "yellow" else -1.0
    bx = rng.uniform(-1.5, 1.5)
    by = rng.uniform(-1.5, 1.5)

    yellow, blue = build_kickoff_formation()
    # Place two allied robots equidistantly contesting the ball
    d_offset = rng.uniform(0.35, 0.55)
    contested = [
        (1, bx - sign * d_offset, by + 0.15, 0.0 if sign > 0 else 3.14159),
        (2, bx - sign * d_offset, by - 0.15, 0.0 if sign > 0 else 3.14159),
    ]
    if team == "yellow":
        for idx, pos in enumerate(contested, start=1):
            yellow[idx] = pos
    else:
        for idx, pos in enumerate(contested, start=1):
            blue[idx] = pos
    return (bx, by), yellow, blue


def build_exp2b_offensive_formation(seed: int, team: str = "yellow") -> Tuple[
    Tuple[float, float],
    List[Tuple[int, float, float, float]],
    List[Tuple[int, float, float, float]],
]:
    """
    Build a controlled offensive scenario for Experiment 2B (Free-Space Positioning),
    placing our attacker in possession in the attacking half against marked defenders.
    """
    rng = random.Random(2000 + seed)
    sign = 1.0 if team == "yellow" else -1.0
    bx = sign * rng.uniform(1.5, 2.8)
    by = rng.uniform(-1.2, 1.2)

    yellow, blue = build_kickoff_formation()
    ours = yellow if team == "yellow" else blue
    opps = blue if team == "yellow" else yellow

    yaw_ours = 0.0 if sign > 0 else 3.14159
    yaw_opps = 3.14159 if sign > 0 else 0.0

    # Attacker with ball + support wings + midfielder
    ours[1] = (1, bx - sign * 0.15, by, yaw_ours)
    ours[2] = (2, bx + sign * 1.2, 2.0, yaw_ours)
    ours[3] = (3, bx + sign * 1.2, -2.0, yaw_ours)
    ours[4] = (4, bx - sign * 1.0, 0.0, yaw_ours)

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


def _execute_run(
    cmd: List[str],
    ball: Tuple[float, float],
    robots_yellow: List[Tuple[int, float, float, float]],
    robots_blue: List[Tuple[int, float, float, float]],
    grsim_ip: str,
    grsim_port: int,
    dry_run: bool,
    settle_s: float = 1.0,
) -> int:
    """Reset the grSim field to initial formation and execute `main.py`."""
    print(f"[Orchestrator] Running: {' '.join(cmd)}")
    if dry_run:
        print(f"[Orchestrator] (dry-run) Would reset_field ball={ball} on {grsim_ip}:{grsim_port}")
        return 0

    reset_field(
        ball=ball,
        ball_vel=(0.0, 0.0),
        robots_yellow=robots_yellow,
        robots_blue=robots_blue,
        ip=grsim_ip,
        port=grsim_port,
    )
    if settle_s > 0:
        time.sleep(settle_s)

    proc = subprocess.Popen(cmd, cwd=PROJECT_ROOT)
    try:
        return proc.wait()
    except KeyboardInterrupt:
        proc.terminate()
        proc.wait(timeout=5)
        raise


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
            _execute_run(cmd, (0.0, 0.0), yellow, blue, args.grsim_ip, args.grsim_port, args.dry_run)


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
                _execute_run(cmd, ball, yellow, blue, args.grsim_ip, args.grsim_port, args.dry_run)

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
                _execute_run(cmd, ball, yellow, blue, args.grsim_ip, args.grsim_port, args.dry_run)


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
        _execute_run(cmd, (0.0, 0.0), yellow, blue, args.grsim_ip, args.grsim_port, args.dry_run)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Orchestrator for paper Experiments 1-3.")
    parser.add_argument("--exp", type=int, required=True, choices=[1, 2, 3], help="Experiment number (1, 2, or 3).")
    parser.add_argument("--team", default="blue", choices=["yellow", "blue"], help="Our team color (default: blue).")
    parser.add_argument("--output-dir", default=os.path.join("experiments", "data"), help="Root directory for telemetry logs.")
    parser.add_argument("--python", default=sys.executable, help="Python executable to run main.py.")
    parser.add_argument("--grsim-ip", default="127.0.0.1", help="grSim replacement IP.")
    parser.add_argument("--grsim-port", type=int, default=20011, help="grSim replacement port.")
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
