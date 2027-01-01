#!/usr/bin/env python3
"""Tests for ReplayController, LayoutVersionStore, diff_layouts, and what-if comparison."""
from __future__ import annotations

import unittest

from valtoryn_facility.replay_sessions import SessionReplayStore
from valtoryn_facility.twin_whatif_engine import (
    LayoutVersionStore,
    ReplayController,
    ReplayPlaybackState,
    WhatIfMetrics,
    compare_whatif_runs,
    diff_layouts,
)


def _sample_layout(name: str = "demo_wh", *, extra_node: bool = False) -> dict:
    nodes = [
        {"id": "n1", "node_type": "charging", "pose": {"x": 0.0, "y": 0.0}},
        {"id": "n2", "node_type": "station", "pose": {"x": 5.0, "y": 0.0}},
    ]
    edges = [
        {"id": "e1", "start_node": "n1", "end_node": "n2", "bidirectional": True},
    ]
    if extra_node:
        nodes.append({"id": "n3", "node_type": "station", "pose": {"x": 10.0, "y": 0.0}})
        edges.append({"id": "e2", "start_node": "n2", "end_node": "n3", "bidirectional": True})
    return {"name": name, "default_speed": 1.2, "nodes": nodes, "edges": edges, "zones": [], "assets": []}


class ReplayControllerTests(unittest.TestCase):
    def test_playback_lifecycle_seek_and_speed(self) -> None:
        frames = [
            {"sim_time": 0.0, "robots": [{"id": "amr_01", "x": 0.0}]},
            {"sim_time": 2.0, "robots": [{"id": "amr_01", "x": 2.0}]},
            {"sim_time": 5.0, "robots": [{"id": "amr_01", "x": 5.0}]},
        ]
        ctrl = ReplayController(frames)
        self.assertEqual(ctrl.state, ReplayPlaybackState.STOPPED)
        self.assertEqual(ctrl.set_speed(4.0), 4.0)
        self.assertEqual(ctrl.set_speed(99.0), 16.0)
        with self.assertRaises(ValueError):
            ctrl.set_speed(0.0)

        ctrl.play()
        f0 = ctrl.step()
        assert f0 is not None
        self.assertEqual(f0["sim_time"], 0.0)
        self.assertEqual(f0["data_origin"], "replayed")
        self.assertFalse(f0["is_live"])

        ctrl.pause()
        self.assertEqual(ctrl.state, ReplayPlaybackState.PAUSED)
        ctrl.resume()
        self.assertEqual(ctrl.state, ReplayPlaybackState.PLAYING)

        sought = ctrl.seek(4.8)
        assert sought is not None
        self.assertEqual(sought["sim_time"], 5.0)
        self.assertFalse(sought["is_live"])

        # Stepping at end pauses cleanly.
        ctrl.step()
        self.assertEqual(ctrl.state, ReplayPlaybackState.PAUSED)
        ctrl.stop()
        self.assertEqual(ctrl.status()["index"], 0)

    def test_step_covers_recorded_time_at_1x_with_unequal_frame_times(self) -> None:
        times = [0.0, 0.5, 0.7, 2.0, 5.0]
        ctrl = ReplayController([{"sim_time": t} for t in times])
        ctrl.set_speed(1.0)
        ctrl.play()

        played = ctrl.step()
        assert played is not None
        self.assertEqual(played["sim_time"], 0.0)
        self.assertEqual(ctrl.status()["sim_time"], 0.7)  # position 1.0 s, latest frame at or before it
        self.assertEqual(ctrl.status()["index"], 2)

        ctrl.step()  # position 2.0 s
        self.assertEqual(ctrl.status()["sim_time"], 2.0)
        self.assertEqual(ctrl.status()["index"], 3)

    def test_step_at_quarter_speed_covers_a_quarter_second(self) -> None:
        times = [0.0, 0.5, 2.0, 2.2, 5.0]
        ctrl = ReplayController([{"sim_time": t} for t in times])
        ctrl.set_speed(0.25)
        ctrl.play()

        ctrl.step()  # position 0.25 s: still the first frame
        self.assertEqual(ctrl.status()["sim_time"], 0.0)
        self.assertEqual(ctrl.status()["index"], 0)
        ctrl.step()  # position 0.5 s: the frame recorded at 0.5 s
        self.assertEqual(ctrl.status()["sim_time"], 0.5)
        self.assertEqual(ctrl.status()["index"], 1)

    def test_step_at_16x_skips_frames_and_pauses_at_the_end(self) -> None:
        times = [0.0, 1.0, 2.5, 10.0, 20.0, 30.0]
        ctrl = ReplayController([{"sim_time": t} for t in times])
        ctrl.set_speed(16.0)
        ctrl.play()

        played = ctrl.step()
        assert played is not None
        self.assertEqual(played["sim_time"], 0.0)
        self.assertEqual(ctrl.status()["sim_time"], 10.0)  # 16 s in, frames at 1.0 and 2.5 skipped
        self.assertEqual(ctrl.status()["state"], "PLAYING")

        ctrl.step()  # another 16 s passes the end of the recording
        self.assertEqual(ctrl.status()["sim_time"], 30.0)
        self.assertEqual(ctrl.status()["index"], len(times) - 1)
        self.assertEqual(ctrl.status()["state"], "PAUSED")

        ctrl.step()  # a paused controller stays on the last frame
        self.assertEqual(ctrl.status()["sim_time"], 30.0)
        self.assertEqual(ctrl.status()["state"], "PAUSED")

    def test_set_speed_refuses_a_non_finite_multiplier(self) -> None:
        ctrl = ReplayController([{"sim_time": 0.0}, {"sim_time": 1.0}])
        for bad in (float("nan"), float("inf"), float("-inf")):
            with self.subTest(speed=bad):
                with self.assertRaises(ValueError):
                    ctrl.set_speed(bad)
                self.assertEqual(ctrl.speed, 1.0)

    def test_integration_with_session_replay_store(self) -> None:
        store = SessionReplayStore(db_path=":memory:")
        try:
            sess = store.start_session("wh-1", name="Test Run", seed=42)
            base_robot = {"robot_id": "r1", "status": "IDLE", "at_node": "n1", "pose": {"x": 0.0, "y": 0.0}, "battery_pct": 85.0}
            store.record_frame(sess["session_id"], "wh-1", {"sim": {"sim_time": 0.0}, "robots": [base_robot], "orders": [], "analytics": {}})
            store.record_frame(sess["session_id"], "wh-1", {"sim": {"sim_time": 1.0}, "robots": [{**base_robot, "pose": {"x": 1.0, "y": 0.0}}], "orders": [], "analytics": {}})
            store.stop_session(sess["session_id"], "wh-1")
            frames = store.get_frames(sess["session_id"], "wh-1")["frames"]
            ctrl = ReplayController(frames)
            self.assertEqual(ctrl.frame_count, 2)
            self.assertEqual(ctrl.play(), ReplayPlaybackState.PLAYING)
        finally:
            store.close()


class LayoutVersionAndWhatIfTests(unittest.TestCase):
    def test_layout_store_validates_versions_and_diffs(self) -> None:
        store = LayoutVersionStore()
        bad = {"name": "bad", "nodes": [{"id": "n1", "pose": {"x": 0, "y": 0}}], "edges": []}
        with self.assertRaises(ValueError):
            store.save_version(bad)

        v1 = store.save_version(_sample_layout("wh_a", extra_node=False), note="initial")
        v2 = store.save_version(_sample_layout("wh_a", extra_node=True), note="added n3")
        self.assertEqual(v1["version"], 1)
        self.assertEqual(v2["version"], 2)
        self.assertEqual(len(store.list_versions("wh_a")), 2)

        d = diff_layouts(v1["layout"], v2["layout"])
        self.assertEqual(d["nodes"]["added"], ["n3"])
        self.assertEqual(d["edges"]["added"], ["e2"])
        self.assertEqual(d["nodes"]["removed"], [])

    def test_compare_whatif_runs_computes_exact_deltas(self) -> None:
        base = WhatIfMetrics("baseline_4_robots", 42, 120.0, 40.0, 500.0, 900.0, 72.0, 300.0, 1, 8.0, 95.0)
        var = WhatIfMetrics("variant_6_robots", 42, 155.0, 34.0, 480.0, 860.0, 68.0, 260.0, 0, 0.0, 99.0)
        report = compare_whatif_runs(base, [var])
        deltas = report["variants"][0]["delta_vs_baseline"]
        self.assertEqual(deltas["throughput_per_hr"], 35.0)
        self.assertEqual(deltas["avg_mission_duration_s"], -6.0)
        self.assertEqual(deltas["deadlock_count"], -1.0)
        self.assertEqual(deltas["deadline_success_rate_pct"], 4.0)

        with self.assertRaises(ValueError):
            compare_whatif_runs(base, [])


if __name__ == "__main__":
    unittest.main()
