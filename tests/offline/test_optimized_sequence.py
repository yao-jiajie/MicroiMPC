"""Check target handovers and replay against independently known motion."""
from copy import deepcopy
import ast
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from run_optimized_sequence import (analytic_positions, export_replay, load_targets, verify_segments,
                                    publish_replay, main, TARGETS, VIEWER, PRODUCT, HPIPM,
                                    selected_query_options, GEOMETRY_QUERY_OPTIONS, ENVIRONMENT_QUERY_OPTIONS,
                                    RIGID_QUERY_OPTIONS, SELF_QUERY_OPTIONS, WORKING_SET_QP_PROFILE,
                                    OPENLOOP_RECOVERY_QP_PROFILE, OPENLOOP_LATENCY_QP_PROFILE, QP_PROFILES,
                                    selected_execution_options, verify_execution_profile)
from audit_target_sequence import validate_directions


class OptimizedSequenceTest(unittest.TestCase):
    def test_execution_profiles_preserve_problem_and_keep_residency_explicit(self):
        self.assertEqual(selected_execution_options("legacy"), {})
        for name in ("paced", "paced-rr1", "paced-rr1-residency"):
            options = selected_execution_options(name)
            self.assertEqual(options["offline_period_s"], .016)
            self.assertEqual(options["original_audit_mode"], "deferred")
            for key in ("safe_distance_m", "terminal_environment_clearance_m", "max_solver_iterations",
                        "hpipm_seed_repair_iterations", "hpipm_primal_check_after", "segment_samples", "targets"):
                self.assertNotIn(key, options)
        self.assertFalse(selected_execution_options("paced-rr1")["cpu_residency"])
        self.assertTrue(selected_execution_options("paced-rr1-residency")["cpu_residency"])

    def test_paced_profile_rejects_native_ignoring_options_or_omitting_audit(self):
        valid = {"trace": [{"completion_from_release_ms": 1.}],
                 "offline_execution": {"release_period_s": .016, "original_audit_mode": "deferred"},
                 "original_geometry_audit": {"complete": True, "passed": True, "sample_period_s": .001, "samples": 16},
                 "query_realtime": {"effective_before_restore": True, "restore_errors": 0, "requested_priority": 1,
                     "before_restore": [{"policy": 2, "priority": 1} for _ in range(7)],
                     "after_restore": [{"policy": 0, "priority": 0} for _ in range(7)]},
                 "cpu_residency": {"enabled": False}}
        verify_execution_profile(valid, "paced-rr1")
        for key in ("offline_execution", "original_geometry_audit", "query_realtime"):
            bad = deepcopy(valid); bad.pop(key)
            with self.subTest(key=key), self.assertRaises(ValueError): verify_execution_profile(bad, "paced-rr1")
        bad = deepcopy(valid); bad["original_geometry_audit"]["samples"] = 15
        with self.assertRaises(ValueError): verify_execution_profile(bad, "paced")
        bad = deepcopy(valid); bad["query_realtime"]["before_restore"][0]["priority"] = 6
        with self.assertRaises(ValueError): verify_execution_profile(bad, "paced-rr1")
        with self.assertRaises(ValueError): verify_execution_profile(valid, "paced-rr1-residency")

    def test_paced_profile_requires_the_measured_seven_lane_problem_before_build(self):
        for profile in ("default", "feasible8"):
            with self.subTest(profile=profile), patch.object(sys, "argv", ["sequence", "--qp-profile", profile,
                    "--execution-profile", "paced"]), patch("run_optimized_sequence.ensure_native") as build:
                with self.assertRaises(SystemExit): main()
                build.assert_not_called()

    def test_feasible_profile_rejects_incompatible_derivatives_or_geometry_before_build(self):
        for profile in ("feasible8","working_set8","openloop_recovery"):
            for extra in (("--fast-geometry-queries",),("--baseline-queries",),
                          ("--baseline-geometry-queries",),("--horizon","16")):
                with self.subTest(profile=profile,extra=extra),patch.object(sys,"argv",["sequence","--qp-profile",profile,*extra]), \
                        patch("run_optimized_sequence.ensure_native") as build:
                    with self.assertRaises(SystemExit): main()
                    build.assert_not_called()

    def test_working_set_profile_matches_measured_full_sequence_configuration(self):
        from benchmark_max_cycle import VARIANTS
        selected=selected_query_options(fast_geometry_queries=True)
        selected.update(WORKING_SET_QP_PROFILE)
        for key,value in VARIANTS["cg_polish8_workers7"].items():
            with self.subTest(key=key): self.assertEqual(selected[key],value)
        self.assertEqual(selected["query_workers"],7)
        self.assertEqual(selected["max_solver_iterations"],8)
        self.assertFalse(selected["pose_jacobians"])
        self.assertFalse(selected["relative_self_jacobians"])

    def test_openloop_profile_matches_completed_benchmark_without_riccati(self):
        from benchmark_openloop_transfer import VARIANTS
        self.assertEqual(OPENLOOP_RECOVERY_QP_PROFILE,
                         {**WORKING_SET_QP_PROFILE, **VARIANTS['seed4']})
        self.assertNotIn('hpipm_riccati_metric', OPENLOOP_RECOVERY_QP_PROFILE)
        self.assertNotIn('hpipm_primal_check_after', WORKING_SET_QP_PROFILE)
        self.assertEqual(QP_PROFILES['default'], {})
        self.assertEqual(OPENLOOP_LATENCY_QP_PROFILE,
                         {**OPENLOOP_RECOVERY_QP_PROFILE, 'max_solver_iterations': 7})

    def test_latency_qp_cap_requires_its_full_execution_profile_before_build(self):
        for execution in ("legacy", "paced", "paced-rr1"):
            with self.subTest(execution=execution), patch.object(sys, "argv", ["sequence", "--qp-profile",
                    "openloop_latency7", "--execution-profile", execution]), patch("run_optimized_sequence.ensure_native") as build:
                with self.assertRaises(SystemExit): main()
                build.assert_not_called()

    def test_query_comparisons_disable_dependent_later_rounds(self):
        selected=selected_query_options(fast_geometry_queries=True)
        for options in (SELF_QUERY_OPTIONS,RIGID_QUERY_OPTIONS,ENVIRONMENT_QUERY_OPTIONS,GEOMETRY_QUERY_OPTIONS):
            for key,value in options.items(): self.assertEqual(selected[key],value)
        old=selected_query_options()
        for key in GEOMETRY_QUERY_OPTIONS: self.assertIs(old[key],False)
        for key,value in ENVIRONMENT_QUERY_OPTIONS.items(): self.assertEqual(old[key],value)
        for flag in ("baseline_queries","baseline_self_queries","baseline_rigid_queries","baseline_environment_queries"):
            options=selected_query_options(fast_geometry_queries=True,**{flag:True})
            for key in GEOMETRY_QUERY_OPTIONS:
                with self.subTest(flag=flag,key=key): self.assertIs(options[key],False)
        for flag in ("baseline_queries","baseline_self_queries","baseline_rigid_queries"):
            options=selected_query_options(**{flag:True})
            self.assertFalse(options["environment_affine_bounds"])
            self.assertFalse(options["query_caller_participates"])
        self.assertEqual(old,selected_query_options(fast_geometry_queries=True,baseline_geometry_queries=True))

    def result(self):
        # A nonzero, small velocity must survive the target boundary unchanged.
        initial = {"q": [0.] * 6, "v": [.001, 0., 0., 0., 0., 0.], "a": [0.] * 6}
        trace, segments = [], []
        previous = initial
        for index in range(2):
            beginning = deepcopy(previous)
            first = len(trace)
            for cycle in range(first, first + 3):
                q = [0.] * 6
                q[0] = (cycle + 1) * .016 * .001
                trace.append({"cycle": cycle, "target_index": index, "q": q,
                              "v": initial["v"].copy(), "a": [0.] * 6, "jerk": [0.] * 6,
                              "nominal_q": [q[0] + .0001] + [0.] * 5})
            previous = {key: deepcopy(trace[-1][key]) for key in ("q", "v", "a")}
            segments.append({"index": index, "start_cycle": first, "end_cycle": len(trace),
                             "initial_state": beginning, "final_state": previous,
                             "goal": previous["q"], "reached": True})
        return {"all_reached": True, "failure": "", "control_period_s": .016,
                "initial_state": initial, "final_state": previous, "trace": trace, "segments": segments,
                "settling": {"position_rad": .001, "velocity_rad_s": .002,
                             "acceleration_rad_s2": .01, "consecutive_cycles": 3}}

    def test_analytic_motion_and_shared_boundary(self):
        result = self.result()
        dense = analytic_positions(result)
        self.assertEqual(len(dense), 97)
        for ms, q in enumerate(dense):
            self.assertAlmostEqual(q[0], ms * .000001, places=14)
        with tempfile.TemporaryDirectory() as directory:
            paths = export_replay(result, Path(directory))
            lines = [p.read_text().splitlines() for p in paths]
            self.assertEqual([len(rows) for rows in lines], [7, 25])
            self.assertEqual([p.name for p in paths], ["reference_16ms.csv", "actual_4ms.csv"])
            self.assertAlmostEqual(float(lines[0][-1].split(',')[0]), .000196, places=14)
            first = (Path(directory) / "target_01_4ms.csv").read_text().splitlines()
            second = (Path(directory) / "target_02_4ms.csv").read_text().splitlines()
            self.assertEqual([len(first),len(second)], [13,13])
            self.assertEqual(first[-1],second[0])
            self.assertEqual(lines[1][12],first[-1])

    def test_changed_boundary_velocity_rejected(self):
        result = self.result()
        result["segments"][1]["initial_state"]["v"][0] = 0
        with self.assertRaisesRegex(ValueError, "handover"):
            verify_segments(result)

    def test_returning_to_original_start_at_handover_rejected(self):
        result = self.result()
        result["segments"][1]["initial_state"]["q"] = result["initial_state"]["q"].copy()
        with self.assertRaisesRegex(ValueError, "handover"):
            verify_segments(result)

    def test_inconsistent_jerk_endpoint_rejected(self):
        result = self.result()
        result["trace"][3]["jerk"][0] = 1.
        with self.assertRaisesRegex(ValueError, "endpoint mismatch"):
            analytic_positions(result)

    def test_transient_velocity_does_not_count_as_settled(self):
        result = self.result()
        result["trace"][0]["v"][0] = .003
        with self.assertRaisesRegex(ValueError, "before q/v/a settled"):
            verify_segments(result)

    def test_failed_sequence_does_not_publish_replay(self):
        result = self.result()
        result["all_reached"] = False
        result["failure"] = "infeasible target"
        with tempfile.TemporaryDirectory() as directory:
            for name in ("actual_1ms.csv", "actual_4ms.csv", "reference_16ms.csv", "target_01_4ms.csv", "target_03_4ms.csv"):
                (Path(directory) / name).write_text("previous successful run\n")
            with self.assertRaisesRegex(ValueError, "infeasible target"):
                export_replay(result, Path(directory))
            self.assertEqual(list(Path(directory).iterdir()), [])

    def test_invalid_target_input_rejected(self):
        base = {"start": [0.] * 6, "targets": [{"name": "one", "position": [0.] * 6}]}
        invalid = []
        for value in ([0.] * 5, [float("nan")] + [0.] * 5, [True] + [0.] * 5):
            data = deepcopy(base)
            data["targets"][0]["position"] = value
            invalid.append(data)
        for key, value in (("targets", []), ("settle_cycles", 1.5), ("settle_velocity_rad_s", -1)):
            invalid.append({**deepcopy(base), key: value})
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "targets.json"
            for data in invalid:
                with self.subTest(data=data):
                    path.write_text(json.dumps(data))
                    with self.assertRaises(ValueError):
                        load_targets(path)

    def test_default_scene_goals_do_not_repeat_or_return_to_start(self):
        config = load_targets(TARGETS)
        poses = [config["start"]] + [target["position"] for target in config["targets"]]
        for i, q in enumerate(poses):
            for previous in poses[:i]:
                self.assertGreater(max(abs(a-b) for a,b in zip(q,previous)), 1e-6)

    def test_default_sequence_preserves_original_start_and_first_goal(self):
        source = ast.parse((TARGETS.parent / "realtime.py").read_text())
        endpoints = {}
        for node in source.body:
            if isinstance(node,ast.Assign):
                for target in node.targets:
                    if isinstance(target,ast.Name) and target.id in ("START","GOAL"):
                        endpoints[target.id] = ast.literal_eval(node.value)
        config = load_targets(TARGETS)
        self.assertEqual(config["start"],endpoints["START"])
        self.assertEqual(config["targets"][0]["position"],endpoints["GOAL"])

    def test_viewer_receives_only_complete_reference_and_actual(self):
        args = SimpleNamespace(no_viz=False, viewer=VIEWER)
        request = {"scene_dir": "assets/machine_2042522135246671872", "safe_distance_m": .03}
        result = self.result()
        result.update(cycles=6, max_cycle_ms=1.0)
        with tempfile.TemporaryDirectory() as directory, \
             patch("run_optimized_sequence.ensure_viewer"), \
             patch("run_optimized_sequence.subprocess.call", return_value=0) as call:
            output = Path(directory)
            self.assertEqual(publish_replay(result, request, output, args, PRODUCT, HPIPM), 0)
            command = call.call_args.args[0]
            paths = [Path(command[i+1]).name for i,x in enumerate(command) if x == "--path"]
            periods = [float(command[i+1]) for i,x in enumerate(command) if x == "--sample-period"]
            self.assertEqual(paths, ["reference_16ms.csv", "actual_4ms.csv"])
            self.assertEqual(periods, [.016,.004])
            self.assertIn("--play",command)
            self.assertEqual(Path(command[command.index("--targets")+1]).name,"target_positions.csv")

    def test_replay_requires_both_terminal_clearance_and_full_duration_to_match(self):
        for terminal, steps, should_pass in ((20, 8, True), (30, 8, False), (20, 1, False)):
            saved = {"request": {"horizon": 32, "safe_distance_m": .030,
                                  "terminal_environment_clearance_m": .020,
                                  "environment_clearance_full_steps": 8},
                     "result": self.result(), "targets_sha256": "fixture", "source_manifest_sha256": "fixture"}
            argv = ["sequence", "--replay-only", "--terminal-clearance-mm", str(terminal),
                    "--clearance-full-steps", str(steps)]
            with self.subTest(terminal=terminal, steps=steps), patch.object(sys, "argv", argv), \
                    patch("run_optimized_sequence.load_targets", return_value={"targets": []}), \
                    patch("run_optimized_sequence.read_json", side_effect=[{}, saved]), \
                    patch("run_optimized_sequence.sha", return_value="fixture"), \
                    patch("run_optimized_sequence.publish_replay", return_value=0) as publish:
                if should_pass:
                    self.assertEqual(main(), 0)
                    publish.assert_called_once()
                else:
                    with self.assertRaisesRegex(ValueError, "different.*clearance"):
                        main()
                    publish.assert_not_called()

    def test_unspecified_terminal_clearance_keeps_the_selected_asset_threshold(self):
        saved = {"request": {"horizon": 32, "safe_distance_m": .042},
                 "result": self.result(), "targets_sha256": "fixture", "source_manifest_sha256": "fixture"}
        with patch.object(sys, "argv", ["sequence", "--replay-only"]), \
                patch("run_optimized_sequence.load_targets", return_value={"targets": []}), \
                patch("run_optimized_sequence.read_json", side_effect=[{}, saved]), \
                patch("run_optimized_sequence.sha", return_value="fixture"), \
                patch("run_optimized_sequence.publish_replay", return_value=0) as publish:
            self.assertEqual(main(), 0)
            publish.assert_called_once()

    def test_invalid_clearance_arguments_reject_before_build_or_execution(self):
        for option, value in (("--terminal-clearance-mm", "nan"), ("--terminal-clearance-mm", "-1"),
                              ("--clearance-full-steps", "0"), ("--clearance-full-steps", "33")):
            with self.subTest(option=option, value=value), patch.object(sys, "argv", ["sequence", option, value]), \
                    patch("run_optimized_sequence.ensure_native") as build:
                with self.assertRaises(SystemExit):
                    main()
                build.assert_not_called()

    def test_whole_arm_obstruction_does_not_require_tcp_line_intersection(self):
        config = {"require_unfiltered_robot_environment_collision": True,
                  "ingress_pairs": [{"sector": "left_front", "outside": "out", "inside": "in"}]}
        segments = [{"name": "out", "world_tcp_m": [-.5, .8, .4]},
                    {"name": "in", "world_tcp_m": [-.2, .9, .4]}]
        leg = {"from_name": "out", "to_name": "in", "unfiltered_robot_environment_collision": True,
               "unfiltered_reference_witness": {"signed_distance_m": -.0002,
                    "pair": "/robot0/link3|obs/frame", "time_s": .24}}
        self.assertTrue(validate_directions(config, segments, [leg])[0]["passed"])
        # A clearance shortfall without physical arm/environment penetration
        # cannot be presented as the requested obstruction witness.
        leg["unfiltered_reference_witness"]["signed_distance_m"] = .005
        with self.assertRaisesRegex(ValueError, "whole-arm obstruction"):
            validate_directions(config, segments, [leg])

    def test_transfer_legs_also_require_whole_arm_obstruction(self):
        config = {"require_unfiltered_robot_environment_collision": True}
        clear = {"from_name": "inside", "to_name": "next_outside",
                 "unfiltered_robot_environment_collision": False, "unfiltered_reference_witness": None}
        with self.assertRaisesRegex(ValueError, "consecutive leg"):
            validate_directions(config, [], [clear])


if __name__ == "__main__":
    unittest.main()
