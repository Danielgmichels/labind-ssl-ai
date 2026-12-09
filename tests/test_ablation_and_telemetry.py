import csv
import json
import os
import tempfile
import time
import types
import unittest

from communication.RefereeClient import parse_referee_packet
from experiments.analyze_experiments import analyze_all
from experiments.match_logger import (
    CYCLE_COLUMNS,
    EVENT_COLUMNS,
    MatchTelemetryLogger,
    TacticalEventTracker,
)
from experiments.plot_results import plot_all
from experiments.run_experiment import (
    _encode_ws_text_frame,
    build_arg_parser as build_orch_arg_parser,
    build_exp2a_dispute_formation,
    build_exp2b_offensive_formation,
    build_gc_reset_messages,
    build_kickoff_formation,
    build_run_command,
    compute_neutral_drop_position,
    run_experiment_1,
    run_experiment_2,
    run_experiment_3,
)
from state import ssl_gc_game_event_pb2, ssl_gc_referee_message_pb2

from behavior_tree.actions import ActionPositionForPass, ActionShieldBall
from behavior_tree.conditions import (
    ConditionEvaluateFreeSpace,
    ConditionEvaluatePass,
    ConditionEvaluateShot,
    ConditionIsPassClear,
    ConditionIsPathClear,
)
from behavior_tree.trees.attacker import build_atacante_apoio_tree, build_attacker_tree
from behavior_tree.trees.master import build_master_tree
from main import (
    build_arg_parser,
    extract_max_pass_score,
    extract_max_shot_score,
    resolve_ablation_config,
)
from strategy.Maestro import maestro_distribui_papeis
from strategy.tactical_utils import PassCandidate, PassDecision, ShotCandidate, ShotDecision


def _collect_nodes(node):
    """Recursively collect all nodes in a Behavior Tree."""
    nodes = [node]
    for child in getattr(node, "children", []):
        nodes.extend(_collect_nodes(child))
    return nodes


def _make_robot(robot_id, x, y, yaw=0.0):
    pos = types.SimpleNamespace(x=x, y=y, orientation=yaw, theta=yaw)
    return types.SimpleNamespace(id=robot_id, x=x, y=y, yaw=yaw, pos=pos)


class TestAblationConfigAndCLI(unittest.TestCase):
    def test_ablation_presets(self):
        parser = build_arg_parser()

        cfg_v1 = resolve_ablation_config(parser.parse_args(["--ablation", "V1"]))
        self.assertEqual(cfg_v1["planner"], "LEGACY_APF")
        self.assertFalse(cfg_v1["enable_utility"])
        self.assertFalse(cfg_v1["enable_shielding"])

        cfg_v2 = resolve_ablation_config(parser.parse_args(["--ablation", "V2"]))
        self.assertEqual(cfg_v2["planner"], "LEGACY_APF")
        self.assertTrue(cfg_v2["enable_utility"])
        self.assertFalse(cfg_v2["enable_shielding"])

        cfg_v2b = resolve_ablation_config(parser.parse_args(["--ablation", "V2B"]))
        self.assertEqual(cfg_v2b["planner"], "LEGACY_APF")
        self.assertTrue(cfg_v2b["enable_utility"])
        self.assertTrue(cfg_v2b["enable_shielding"])

        cfg_v3 = resolve_ablation_config(parser.parse_args(["--ablation", "V3"]))
        self.assertEqual(cfg_v3["planner"], "C_VG")
        self.assertTrue(cfg_v3["enable_utility"])
        self.assertTrue(cfg_v3["enable_shielding"])

    def test_cli_overrides_and_experiment_flags(self):
        parser = build_arg_parser()
        args = parser.parse_args([
            "--team", "blue",
            "--ablation", "V3",
            "--planner", "LEGACY_APF",
            "--no-hysteresis",
            "--no-pass-transfer",
            "--no-free-space",
            "--log-dir", "experiments/data/test",
            "--run-id", "exp_001",
            "--duration-s", "12.5",
            "--max-cycles", "750",
            "--quiet",
        ])
        cfg = resolve_ablation_config(args)
        self.assertEqual(args.team, "blue")
        self.assertEqual(cfg["planner"], "LEGACY_APF")
        self.assertFalse(cfg["enable_hysteresis"])
        self.assertFalse(cfg["enable_pass_transfer"])
        self.assertFalse(cfg["enable_free_space"])
        self.assertEqual(args.log_dir, "experiments/data/test")
        self.assertEqual(args.run_id, "exp_001")
        self.assertAlmostEqual(args.duration_s, 12.5)
        self.assertEqual(args.max_cycles, 750)
        self.assertTrue(args.quiet)


class TestBehaviorTreeAblationVariants(unittest.TestCase):
    def test_v1_tree_uses_binary_conditions_without_shielding(self):
        tree = build_attacker_tree(enable_utility=False, enable_shielding=False)
        node_types = {type(n) for n in _collect_nodes(tree)}
        self.assertIn(ConditionIsPathClear, node_types)
        self.assertIn(ConditionIsPassClear, node_types)
        self.assertNotIn(ConditionEvaluateShot, node_types)
        self.assertNotIn(ConditionEvaluatePass, node_types)
        self.assertNotIn(ActionShieldBall, node_types)

    def test_v2_tree_uses_utility_without_shielding(self):
        tree = build_attacker_tree(enable_utility=True, enable_shielding=False)
        node_types = {type(n) for n in _collect_nodes(tree)}
        self.assertIn(ConditionEvaluateShot, node_types)
        self.assertIn(ConditionEvaluatePass, node_types)
        self.assertNotIn(ActionShieldBall, node_types)

    def test_v2b_and_v3_trees_enable_utility_and_shielding(self):
        tree = build_master_tree(enable_utility=True, enable_shielding=True, enable_free_space=True)
        node_types = {type(n) for n in _collect_nodes(tree)}
        self.assertIn(ConditionEvaluateShot, node_types)
        self.assertIn(ConditionEvaluatePass, node_types)
        self.assertIn(ActionShieldBall, node_types)
        self.assertIn(ConditionEvaluateFreeSpace, node_types)

    def test_no_free_space_uses_fixed_anchors(self):
        tree = build_atacante_apoio_tree(2.5, 4, 45.0, enable_free_space=False)
        nodes = _collect_nodes(tree)
        node_types = {type(n) for n in nodes}
        self.assertNotIn(ConditionEvaluateFreeSpace, node_types)
        pos_actions = [n for n in nodes if isinstance(n, ActionPositionForPass)]
        self.assertTrue(len(pos_actions) > 0)
        for act in pos_actions:
            self.assertFalse(act.use_free_space)


class TestMaestroAblationToggles(unittest.TestCase):
    def test_hysteresis_toggle_controls_attacker_switch(self):
        ball = types.SimpleNamespace(x=0.0, y=0.0)
        r1 = _make_robot(1, 1.0, 0.0)   # Slightly further from ball
        r2 = _make_robot(2, 0.8, 0.0)   # 0.2m closer to ball (< 0.5m hysteresis band)
        team = [_make_robot(0, -5.0, 0.0), r1, r2]
        last_roles = {0: "GOLEIRO", 1: "ATACANTE", 2: "MEIA_ARMADOR"}

        roles_with_hyst = maestro_distribui_papeis(
            team, ball, enemy_goal_x=6.0, last_roles=last_roles, enable_hysteresis=True
        )
        self.assertEqual(roles_with_hyst[1], "ATACANTE")

        roles_no_hyst = maestro_distribui_papeis(
            team, ball, enemy_goal_x=6.0, last_roles=last_roles, enable_hysteresis=False
        )
        self.assertEqual(roles_no_hyst[2], "ATACANTE")

    def test_pass_transfer_toggle_controls_early_promotion(self):
        ball = types.SimpleNamespace(x=0.0, y=0.0)
        r1 = _make_robot(1, 0.3, 0.0)   # Passer close to ball
        r2 = _make_robot(2, 1.5, 0.0)   # Intended receiver further from ball
        team = [_make_robot(0, -5.0, 0.0), r1, r2]
        last_roles = {0: "GOLEIRO", 1: "ATACANTE", 2: "ATACANTE_APOIO_ESQ"}
        recent_pass = time.time() - 0.2

        roles_transfer_on = maestro_distribui_papeis(
            team, ball, enemy_goal_x=6.0, last_roles=last_roles,
            last_pass_time=recent_pass, pass_target_robot=2, last_passer_id=1,
            enable_pass_transfer=True,
        )
        self.assertEqual(roles_transfer_on[2], "ATACANTE")

        roles_transfer_off = maestro_distribui_papeis(
            team, ball, enemy_goal_x=6.0, last_roles=last_roles,
            last_pass_time=recent_pass, pass_target_robot=2, last_passer_id=1,
            enable_pass_transfer=False,
        )
        self.assertEqual(roles_transfer_off[1], "ATACANTE")


class TestRefereeClientParsing(unittest.TestCase):
    def test_parse_referee_packet_scores_fouls_and_events(self):
        msg = ssl_gc_referee_message_pb2.Referee()
        msg.packet_timestamp = 123456
        msg.stage = ssl_gc_referee_message_pb2.Referee.NORMAL_FIRST_HALF
        msg.command = ssl_gc_referee_message_pb2.Referee.NORMAL_START
        msg.command_counter = 1
        msg.command_timestamp = 123456
        for team_info in (msg.yellow, msg.blue):
            team_info.red_cards = 0
            team_info.timeouts = 4
            team_info.timeout_time = 300000000
            team_info.goalkeeper = 0
        msg.yellow.name = "LabIND"
        msg.yellow.score = 3
        msg.yellow.yellow_cards = 1
        msg.yellow.foul_counter = 2
        msg.blue.name = "RoboTeam"
        msg.blue.score = 1
        msg.blue.yellow_cards = 0
        msg.blue.foul_counter = 4
        msg.designated_position.x = 1500.0
        msg.designated_position.y = -2500.0
        ev = msg.game_events.add()
        ev.type = ssl_gc_game_event_pb2.GameEvent.GOAL

        parsed = parse_referee_packet(msg.SerializeToString())
        self.assertEqual(parsed["command"], "NORMAL_START")
        self.assertEqual(parsed["stage"], "NORMAL_FIRST_HALF")
        self.assertEqual(parsed["designated_pos"], (1.5, -2.5))
        self.assertEqual(parsed["yellow_score"], 3)
        self.assertEqual(parsed["blue_score"], 1)
        self.assertEqual(parsed["yellow_fouls"], 2)
        self.assertEqual(parsed["blue_fouls"], 4)
        self.assertEqual(parsed["yellow_cards"], 1)
        self.assertEqual(parsed["game_events"], ["GOAL"])


class TestMatchTelemetryLoggerAndTracker(unittest.TestCase):
    def test_buffered_1500_cycles_and_flush_on_close(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            logger = MatchTelemetryLogger(
                log_dir=tmpdir,
                run_id="synthetic_1500",
                metadata={"ablation": "V3", "planner": "C_VG", "team": "yellow"},
                flush_every=1200,
            )

            for i in range(1, 1501):
                logger.log_cycle({
                    "cycle_idx": i,
                    "timestamp_s": round(i / 60.0, 6),
                    "referee_cmd": "NORMAL_START",
                    "perception_ms": 0.4,
                    "maestro_ms": 0.2,
                    "bt_utility_ms": 0.8,
                    "navigation_ms": 1.5,
                    "navigation_max_robot_ms": 0.6,
                    "comm_ms": 0.1,
                    "total_cycle_ms": 3.0,
                    "active_robots": 11,
                    "ball_x": 0.0,
                    "ball_y": 0.0,
                    "carrier_id": 1,
                    "carrier_team": "OURS",
                    "role_switches": 0,
                    "min_support_opp_dist_m": 1.2,
                    "max_support_pass_score": 0.75,
                    "open_pass_available": 1,
                    "min_inter_robot_dist_m": 0.5,
                    "area_invasion_flag": 0,
                })

            # Before close: exactly 1200 rows flushed
            with open(logger.cycles_path, "r", encoding="utf-8") as f:
                rows_before = list(csv.reader(f))
            self.assertEqual(rows_before[0], CYCLE_COLUMNS)
            self.assertEqual(len(rows_before) - 1, 1200)

            logger.close()

            # After close: all 1500 rows present
            with open(logger.cycles_path, "r", encoding="utf-8") as f:
                rows_after = list(csv.reader(f))
            self.assertEqual(len(rows_after) - 1, 1500)

            with open(logger.metadata_path, "r", encoding="utf-8") as f:
                meta = json.load(f)
            self.assertEqual(meta["ablation"], "V3")
            self.assertIn("git_commit_hash", meta)
            self.assertIn("cpu_cores", meta)

    def test_tactical_event_tracker_events(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            logger = MatchTelemetryLogger(log_dir=tmpdir, run_id="events_test", flush_every=100)
            tracker = TacticalEventTracker(logger, is_yellow=True)

            # Cycle 1: baseline scores & possession start
            tracker.update_events(
                cycle_idx=1, timestamp_s=0.1,
                carrier_id=1, carrier_team="OURS",
                min_inter_robot_dist_m=0.15, area_invasion_flag=1,
                bb_last_pass_time=0.0, bb_last_passer_id=-1, bb_pass_target_robot=-1,
                max_support_pass_score=0.70,
                referee_state={"yellow_score": 0, "blue_score": 0},
            )
            # Cycle 2 (0.2s later): still colliding (debounced!), pass initiated
            tracker.update_events(
                cycle_idx=2, timestamp_s=0.3,
                carrier_id=1, carrier_team="OURS",
                min_inter_robot_dist_m=0.14, area_invasion_flag=1,
                bb_last_pass_time=100.0, bb_last_passer_id=1, bb_pass_target_robot=2,
                max_support_pass_score=0.80,
                referee_state={"yellow_score": 0, "blue_score": 0},
            )
            # Cycle 3 (0.7s later): pass completed by robot 2, goal scored
            tracker.update_events(
                cycle_idx=3, timestamp_s=0.7,
                carrier_id=2, carrier_team="OURS",
                min_inter_robot_dist_m=0.50, area_invasion_flag=0,
                bb_last_pass_time=100.0, bb_last_passer_id=1, bb_pass_target_robot=2,
                max_support_pass_score=0.80,
                referee_state={"yellow_score": 1, "blue_score": 0},
            )
            # Cycle 4 (1.1s later): possession lost > 0.30s
            tracker.update_events(
                cycle_idx=4, timestamp_s=1.1,
                carrier_id=-1, carrier_team="NONE",
                min_inter_robot_dist_m=0.50, area_invasion_flag=0,
                bb_last_pass_time=100.0, bb_last_passer_id=1, bb_pass_target_robot=2,
                max_support_pass_score=0.80,
                referee_state={"yellow_score": 1, "blue_score": 0},
            )
            logger.close()

            with open(logger.events_path, "r", encoding="utf-8") as f:
                rows = list(csv.reader(f))
            self.assertEqual(rows[0], EVENT_COLUMNS)
            event_types = [r[2] for r in rows[1:]]
            self.assertEqual(event_types.count("COLLISION"), 1)
            self.assertIn("AREA_INVASION", event_types)
            self.assertIn("PASS_ATTEMPT", event_types)
            self.assertIn("PASS_COMPLETE", event_types)
            self.assertIn("GOAL_FOR", event_types)
            self.assertIn("POSSESSION_END", event_types)


class TestExperimentOrchestrator(unittest.TestCase):
    def test_formations_have_11_robots_per_team(self):
        y, b = build_kickoff_formation()
        self.assertEqual(len(y), 11)
        self.assertEqual(len(b), 11)
        self.assertTrue(all(x < 0 for _, x, _, _ in b))
        self.assertTrue(all(x > 0 for _, x, _, _ in y))
        ball_2a, y2a, b2a = build_exp2a_dispute_formation(seed=0, team="yellow")
        self.assertEqual(len(ball_2a), 2)
        self.assertEqual(len(y2a), 11)
        self.assertEqual(len(b2a), 11)
        ball_2b, y2b, b2b = build_exp2b_offensive_formation(seed=1, team="blue")
        self.assertEqual(len(ball_2b), 2)
        self.assertEqual(len(y2b), 11)
        self.assertEqual(len(b2b), 11)

    def test_build_run_command_flags(self):
        cmd = build_run_command(
            python_exe="python3",
            team="blue",
            ablation="V3",
            log_dir="experiments/data/exp2a",
            run_id="r01",
            duration_s=120.0,
            no_hysteresis=True,
            no_pass_transfer=True,
            no_free_space=True,
            quiet=True,
        )
        self.assertIn("--team", cmd)
        self.assertIn("blue", cmd)
        self.assertIn("--ablation", cmd)
        self.assertIn("V3", cmd)
        self.assertIn("--no-hysteresis", cmd)
        self.assertIn("--no-pass-transfer", cmd)
        self.assertIn("--no-free-space", cmd)
        self.assertIn("--quiet", cmd)

    def test_dry_run_all_experiments(self):
        parser = build_orch_arg_parser()
        args1 = parser.parse_args(["--exp", "1", "--n-runs", "2", "--variants", "V1", "V3", "--dry-run"])
        run_experiment_1(args1)
        args2 = parser.parse_args(["--exp", "2", "--n-runs", "1", "--dry-run"])
        run_experiment_2(args2)
        args3 = parser.parse_args(["--exp", "3", "--n-runs", "1", "--max-cycles", "10000", "--dry-run"])
        run_experiment_3(args3)

    def test_gc_reset_messages_and_ws_frame(self):
        pre, start = build_gc_reset_messages()
        self.assertEqual(pre[0], {"resetMatch": True})
        self.assertEqual(start["change"]["newCommandChange"]["command"]["type"], "FORCE_START")
        frame = _encode_ws_text_frame('{"resetMatch":true}')
        self.assertEqual(frame[0], 0x81)
        self.assertTrue((frame[1] & 0x80) != 0)
        self.assertEqual(pre[1]["change"]["updateConfigChange"]["matchType"], "FRIENDLY")
        self.assertEqual(compute_neutral_drop_position(2.0, 2.5), (2.0, 1.5))
        self.assertEqual(compute_neutral_drop_position(-2.0, -2.5), (-2.0, -1.5))

    def test_extract_pass_and_shot_scores_from_decisions(self):
        p_cand = PassCandidate(receiver_id=2, receiver_role="ATACANTE_APOIO_ESQ", target_point=(1.0, 2.0), score=0.73)
        p_dec = PassDecision(best_candidate=p_cand, best_target_robot=2, all_candidates=[p_cand])
        self.assertAlmostEqual(extract_max_pass_score(p_dec), 0.73)

        p_low = PassCandidate(receiver_id=3, receiver_role="ATACANTE_APOIO_DIR", target_point=(1.0, -2.0), score=0.38)
        self.assertAlmostEqual(extract_max_pass_score(PassDecision(all_candidates=[p_low])), 0.38)

        s_cand = ShotCandidate(target_y=0.2, score=0.81)
        s_dec = ShotDecision(best_candidate=s_cand, best_target_y=0.2, all_candidates=[s_cand])
        self.assertAlmostEqual(extract_max_shot_score(s_dec), 0.81)


class TestAnalysisAndPlottingSmoke(unittest.TestCase):
    def _write_synthetic_run(self, sub_dir, run_id, meta, n_cycles=600, switches=0, open_pass=1):
        logger = MatchTelemetryLogger(log_dir=sub_dir, run_id=run_id, metadata=meta, flush_every=1200)
        for i in range(1, n_cycles + 1):
            logger.log_cycle({
                "cycle_idx": i,
                "timestamp_s": round(i / 60.0, 6),
                "referee_cmd": "NORMAL_START",
                "perception_ms": 0.4,
                "maestro_ms": 0.2,
                "bt_utility_ms": 0.8,
                "navigation_ms": 1.6,
                "navigation_max_robot_ms": 0.5,
                "comm_ms": 0.1,
                "total_cycle_ms": 3.1,
                "active_robots": 11,
                "ball_x": 0.5,
                "ball_y": 0.0,
                "carrier_id": 1,
                "carrier_team": "OURS" if i % 2 == 0 else "NONE",
                "role_switches": switches if i % 10 == 0 else 0,
                "min_support_opp_dist_m": 1.5 if open_pass else 0.6,
                "max_support_pass_score": 0.75 if open_pass else 0.30,
                "open_pass_available": open_pass,
                "min_inter_robot_dist_m": 0.5,
                "area_invasion_flag": 0,
            })
        logger.log_event("PASS_ATTEMPT", 1.0, 60, actor_id=1, target_id=2, score_value=0.75)
        logger.log_event("PASS_COMPLETE", 1.5, 90, actor_id=1, target_id=2, score_value=0.75, duration_s=0.5)
        logger.log_event("SHOT_TAKEN", 2.0, 120, actor_id=1, score_value=0.80)
        logger.log_event("POSSESSION_END", 2.5, 150, actor_id=1, duration_s=1.5)
        logger.close()

    def test_analyze_and_plot_end_to_end_smoke(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            data_dir = os.path.join(tmpdir, "data")
            out_dir = os.path.join(tmpdir, "results")

            for v in ("V1", "V2", "V2B", "V3"):
                for r in range(1, 4):
                    self._write_synthetic_run(
                        os.path.join(data_dir, "exp1"),
                        f"exp1_{v}_blue_r{r:02d}",
                        {"ablation": v, "team": "blue"},
                    )
            for mode, hyst, sw in [("maestro_on", True, 0), ("maestro_off", False, 1)]:
                for r in range(1, 3):
                    self._write_synthetic_run(
                        os.path.join(data_dir, "exp2a"),
                        f"exp2a_{mode}_blue_r{r:02d}",
                        {"enable_hysteresis": hyst, "team": "blue"},
                        switches=sw,
                    )
            for mode, fs in [("freespace_on", True), ("freespace_off", False)]:
                for r in range(1, 3):
                    self._write_synthetic_run(
                        os.path.join(data_dir, "exp2b"),
                        f"exp2b_{mode}_blue_r{r:02d}",
                        {"enable_free_space": fs, "team": "blue"},
                        open_pass=1 if fs else 0,
                    )
            self._write_synthetic_run(
                os.path.join(data_dir, "exp3"),
                "exp3_V3_latency_blue_r01",
                {"ablation": "V3", "team": "blue"},
                n_cycles=700,
            )

            analyze_all(data_dir, out_dir, target_n=3)
            plot_all(data_dir, out_dir)

            expected_files = [
                "live_progress.md",
                "stats_report.md",
                "table_ablation_matches.tex",
                "table_exp2_maestro_freespace.tex",
                "table_latency_budget.tex",
                os.path.join("figures", "fig_exp1_ablation.pdf"),
                os.path.join("figures", "fig_exp1_ablation.png"),
                os.path.join("figures", "fig_exp2_maestro_freespace.pdf"),
                os.path.join("figures", "fig_exp2_maestro_freespace.png"),
                os.path.join("figures", "fig_exp3_latency_cdf.pdf"),
                os.path.join("figures", "fig_exp3_latency_cdf.png"),
            ]
            for rel in expected_files:
                self.assertTrue(os.path.exists(os.path.join(out_dir, rel)), f"Missing {rel}")


if __name__ == "__main__":
    unittest.main()
