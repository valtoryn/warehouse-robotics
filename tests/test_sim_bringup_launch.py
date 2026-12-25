"""Offline unit tests for sim_bringup.launch.py missing-file errors and arguments (#344)."""

from __future__ import annotations

import importlib.util
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

LAUNCH_PATH = Path(__file__).resolve().parents[1] / "src" / "valtoryn_bringup" / "launch" / "sim_bringup.launch.py"


def _load_launch_module(fake_values: dict[str, str]):
    declared: list[str] = []

    class FakeLaunchConfig:
        def __init__(self, name: str):
            self.name = name

        def perform(self, _context):
            return fake_values.get(self.name, "")

    class FakeDeclare:
        def __init__(self, name: str, **_kwargs):
            declared.append(name)

    class FakeLD:
        def __init__(self, actions):
            self.actions = actions

    class FakeAction:
        def __init__(self, *args, **kwargs):
            self.args = args
            self.kwargs = kwargs

    stubs: dict[str, types.ModuleType] = {}
    for mod_name in (
        "ament_index_python",
        "ament_index_python.packages",
        "launch",
        "launch.actions",
        "launch.conditions",
        "launch.event_handlers",
        "launch.launch_description_sources",
        "launch.substitutions",
        "launch_ros",
        "launch_ros.actions",
    ):
        stubs[mod_name] = types.ModuleType(mod_name)

    stubs["ament_index_python.packages"].get_package_share_directory = lambda _pkg: "/nonexistent"
    stubs["launch"].LaunchDescription = FakeLD
    stubs["launch.actions"].DeclareLaunchArgument = FakeDeclare
    stubs["launch.actions"].GroupAction = FakeAction
    stubs["launch.actions"].IncludeLaunchDescription = FakeAction
    stubs["launch.actions"].OpaqueFunction = FakeAction
    stubs["launch.actions"].RegisterEventHandler = FakeAction
    stubs["launch.conditions"].IfCondition = FakeAction
    stubs["launch.event_handlers"].OnProcessExit = FakeAction
    stubs["launch.launch_description_sources"].PythonLaunchDescriptionSource = FakeAction
    stubs["launch.substitutions"].LaunchConfiguration = FakeLaunchConfig
    stubs["launch_ros.actions"].Node = FakeAction

    spec = importlib.util.spec_from_file_location("sim_bringup_under_test", LAUNCH_PATH)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    with mock.patch.dict(sys.modules, stubs):
        spec.loader.exec_module(mod)
    return mod, declared


class TestSimBringupLaunch(unittest.TestCase):
    def test_missing_primary_urdf_raises_clear_error(self) -> None:
        mod, _ = _load_launch_module({"urdf_path": "/missing/robot.urdf", "world": "worlds/warehouse.sdf"})
        with self.assertRaises(RuntimeError) as ctx:
            mod._read_urdf("/missing/robot.urdf")
        msg = str(ctx.exception)
        self.assertIn("/missing/robot.urdf", msg)
        self.assertIn("tools/gen_urdf.py", msg)

    def test_existing_urdf_reads_content(self) -> None:
        mod, _ = _load_launch_module({})
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "robot.urdf"
            p.write_text("<robot/>", encoding="utf-8")
            self.assertEqual(mod._read_urdf(str(p)), "<robot/>")

    def test_dead_controllers_file_argument_removed(self) -> None:
        mod, declared = _load_launch_module({})
        mod.generate_launch_description()
        self.assertNotIn("controllers_file", declared)
        self.assertIn("urdf_path", declared)


if __name__ == "__main__":
    unittest.main()
