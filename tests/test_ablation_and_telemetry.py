import time
import types
import unittest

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
from main import build_arg_parser, resolve_ablation_config
from strategy.Maestro import maestro_distribui_papeis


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


if __name__ == "__main__":
    unittest.main()
