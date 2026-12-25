"""Reset between scenario runs in tools/run_scenarios.py.

Every external command is replaced, so this needs no ROS and no Gazebo. It checks the
/initialpose message that would be sent, not that AMCL accepts it.
"""
from __future__ import annotations

import contextlib
import io
import math
import subprocess
import unittest
from pathlib import Path
from unittest import mock

import yaml

from valtoryn_tooling import run_scenarios


class ResetRobotPoseTests(unittest.TestCase):
    def _reset(self, returncode: int = 0, stderr: str = "", **pose: float) -> tuple[list[str], str]:
        """Run the reset; return the /initialpose command and the printed text."""
        published = subprocess.CompletedProcess([], returncode, "", stderr)
        printed = io.StringIO()
        with mock.patch.object(run_scenarios, "_run_bounded", return_value=published) as bounded, \
                mock.patch.object(run_scenarios.subprocess, "run"), \
                mock.patch.object(run_scenarios.time, "sleep"), \
                contextlib.redirect_stdout(printed):
            run_scenarios.reset_robot_pose(Path("setup.bash"), **pose)
        bounded.assert_called_once()
        return bounded.call_args.args[0], printed.getvalue()

    def test_initialpose_message_is_yaml_with_the_requested_pose(self):
        command, _ = self._reset(x=-7.0, y=4.0, yaw=-math.pi / 2)
        self.assertEqual(
            command[-3:-1], ["/initialpose", "geometry_msgs/msg/PoseWithCovarianceStamped"]
        )
        half = 0.7071068
        self.assertEqual(yaml.safe_load(command[-1]), {
            "header": {"frame_id": "map"},
            "pose": {"pose": {
                "position": {"x": -7.0, "y": 4.0, "z": 0.0},
                "orientation": {"z": -half, "w": half},
            }},
        })

    def test_failed_publish_prints_a_warning(self):
        _, printed = self._reset(returncode=124, stderr="[timed out after 15 s]")
        self.assertRegex(printed, r"WARNING: .*/initialpose.*124.*timed out after 15 s")

    def test_successful_publish_prints_no_warning(self):
        _, printed = self._reset()
        self.assertNotIn("WARNING", printed)


if __name__ == "__main__":
    unittest.main()
