#!/usr/bin/env python3
"""Regression tests for maintenance start/complete state checks and pause preservation."""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from valtoryn_facility.state_io import load_state, save_state

from tests.test_api_scopes import OPERATOR, ScopeTestBase, bearer


class V2MaintenanceLifecycleTests(ScopeTestBase):
    def setUp(self) -> None:
        self.serve(credentials=(OPERATOR,))
        self.headers = bearer(OPERATOR.token)
        self.coord = self.server.service.coordinator
        self.twin = self.server.service.twin
        self.rid = sorted(self.coord.robots)[0]

    def test_complete_without_start_returns_409_and_changes_nothing(self) -> None:
        self.coord.pause_robot(self.rid)
        status, fault_payload = self.request(
            "POST",
            "/v2/maintenance/fault",
            {"robot_id": self.rid, "fault_kind": "motor_overtemp"},
            headers=self.headers,
        )
        self.assertEqual(status, 200, fault_payload)
        history_before = list(self.twin.maintenance.history)
        profile_before = self.twin.maintenance.ensure_robot(self.rid).to_dict()
        self.assertIn("motor_overtemp", profile_before["active_faults"])

        status, payload = self.request(
            "POST",
            f"/v2/maintenance/{self.rid}/complete",
            {},
            headers=self.headers,
        )
        self.assertEqual(status, 409, payload)
        self.assertIn("not in maintenance", payload["error"]["detail"])

        # Pause, faults, and history must remain untouched.
        self.assertIn(self.rid, self.coord.paused)
        profile_after = self.twin.maintenance.ensure_robot(self.rid).to_dict()
        self.assertEqual(profile_after["active_faults"], profile_before["active_faults"])
        self.assertEqual(profile_after["last_service_at"], profile_before["last_service_at"])
        self.assertEqual(list(self.twin.maintenance.history), history_before)

    def test_second_start_returns_409_and_writes_no_second_entry(self) -> None:
        status, first = self.request(
            "POST",
            f"/v2/maintenance/{self.rid}/start",
            {},
            headers=self.headers,
        )
        self.assertEqual(status, 200, first)
        history_after_first = list(self.twin.maintenance.history)
        started_at = first["profile"]["maintenance_started_at"]

        status, second = self.request(
            "POST",
            f"/v2/maintenance/{self.rid}/start",
            {},
            headers=self.headers,
        )
        self.assertEqual(status, 409, second)
        self.assertIn("already in maintenance", second["error"]["detail"])
        self.assertEqual(list(self.twin.maintenance.history), history_after_first)
        self.assertEqual(
            self.twin.maintenance.ensure_robot(self.rid).maintenance_started_at,
            started_at,
        )

    def test_robot_paused_before_maintenance_stays_paused_after_complete(self) -> None:
        self.coord.pause_robot(self.rid)
        status, started = self.request(
            "POST",
            f"/v2/maintenance/{self.rid}/start",
            {},
            headers=self.headers,
        )
        self.assertEqual(status, 200, started)
        self.assertTrue(started["profile"]["in_maintenance"])

        status, completed = self.request(
            "POST",
            f"/v2/maintenance/{self.rid}/complete",
            {},
            headers=self.headers,
        )
        self.assertEqual(status, 200, completed)
        self.assertFalse(completed["profile"]["in_maintenance"])
        self.assertIn(self.rid, self.coord.paused)

    def test_estop_during_maintenance_still_holds_robot_after_complete(self) -> None:
        status, _ = self.request(
            "POST",
            f"/v2/maintenance/{self.rid}/start",
            {},
            headers=self.headers,
        )
        self.assertEqual(status, 200)
        status, _ = self.request(
            "POST",
            "/v2/estop",
            {"reason": "test stop during maintenance"},
            headers=self.headers,
        )
        self.assertEqual(status, 200)

        status, completed = self.request(
            "POST",
            f"/v2/maintenance/{self.rid}/complete",
            {},
            headers=self.headers,
        )
        self.assertEqual(status, 200, completed)
        self.assertIn(self.rid, self.coord.paused)

        # Releasing the e-stop resumes the robot since it was not paused before maintenance.
        status, _ = self.request("POST", "/v2/estop/release", {}, headers=self.headers)
        self.assertEqual(status, 200)
        self.assertNotIn(self.rid, self.coord.paused)

    def test_pre_maintenance_pause_survives_estop_during_maintenance(self) -> None:
        self.coord.pause_robot(self.rid)
        status, _ = self.request(
            "POST",
            f"/v2/maintenance/{self.rid}/start",
            {},
            headers=self.headers,
        )
        self.assertEqual(status, 200)
        status, _ = self.request("POST", "/v2/estop", {"reason": "test"}, headers=self.headers)
        self.assertEqual(status, 200)
        status, _ = self.request(
            "POST",
            f"/v2/maintenance/{self.rid}/complete",
            {},
            headers=self.headers,
        )
        self.assertEqual(status, 200)
        self.assertIn(self.rid, self.coord.paused)

        status, _ = self.request("POST", "/v2/estop/release", {}, headers=self.headers)
        self.assertEqual(status, 200)
        self.assertIn(self.rid, self.coord.paused)

    def test_robot_added_again_after_removal_in_maintenance_starts_clean(self) -> None:
        status, _ = self.request(
            "POST",
            f"/v2/maintenance/{self.rid}/start",
            {},
            headers=self.headers,
        )
        self.assertEqual(status, 200)
        self.twin.remove_v2_robot(self.rid)
        self.twin.add_v2_robot(robot_id=self.rid)
        self.assertFalse(self.twin.maintenance.is_in_maintenance(self.rid))

        status, payload = self.request(
            "POST",
            f"/v2/maintenance/{self.rid}/start",
            {},
            headers=self.headers,
        )
        self.assertEqual(status, 200, payload)
        self.assertIn(self.rid, self.coord.paused)


class MaintenanceStartedOnEitherPageAgreesTests(ScopeTestBase):
    """One record and one effect for the health API and the 3D view's panel (#475)."""

    def setUp(self) -> None:
        self.serve(credentials=(OPERATOR,))
        self.headers = bearer(OPERATOR.token)
        self.coord = self.server.service.coordinator
        self.twin = self.server.service.twin
        self.rid = sorted(self.coord.robots)[0]

    def _v1(self, action: str):
        return self.request(
            "POST",
            "/health/maintenance",
            {"robot_id": self.rid, "action": action},
            headers=self.headers,
        )

    def _v2(self, action: str):
        return self.request(
            "POST", f"/v2/maintenance/{self.rid}/{action}", {}, headers=self.headers
        )

    def _v1_in_maintenance(self) -> bool:
        status, payload = self.request("GET", "/health/fleet", None, headers=self.headers)
        self.assertEqual(status, 200, payload)
        for robot in payload["robots"]:
            if robot["robot_id"] == self.rid:
                return bool(robot["in_maintenance"])
        self.fail(f"{self.rid} missing from the v1 health snapshot")

    def test_the_two_pages_read_one_record(self) -> None:
        self.assertIs(self.twin.maintenance, self.coord.maintenance)
        self.assertIs(self.coord.health_engine.maintenance_manager, self.coord.maintenance)

    def test_started_on_the_health_api_and_completed_in_the_panel(self) -> None:
        status, started = self._v1("start")
        self.assertEqual(status, 200, started)
        self.assertIn(self.rid, self.coord.paused)
        self.assertFalse(self.coord.robots[self.rid].available)
        self.assertTrue(self._v1_in_maintenance())
        self.assertTrue(self.twin.maintenance.is_in_maintenance(self.rid))

        status, completed = self._v2("complete")
        self.assertEqual(status, 200, completed)
        self.assertNotIn(self.rid, self.coord.paused)
        self.assertTrue(self.coord.robots[self.rid].available)
        self.assertFalse(self._v1_in_maintenance())
        self.assertFalse(self.twin.maintenance.is_in_maintenance(self.rid))

    def test_started_in_the_panel_and_completed_on_the_health_api(self) -> None:
        status, started = self._v2("start")
        self.assertEqual(status, 200, started)
        self.assertIn(self.rid, self.coord.paused)
        self.assertFalse(self.coord.robots[self.rid].available)
        self.assertTrue(self._v1_in_maintenance())

        status, completed = self._v1("complete")
        self.assertEqual(status, 200, completed)
        self.assertNotIn(self.rid, self.coord.paused)
        self.assertTrue(self.coord.robots[self.rid].available)
        self.assertFalse(self._v1_in_maintenance())

    def test_a_second_start_from_the_other_page_is_refused(self) -> None:
        status, _ = self._v1("start")
        self.assertEqual(status, 200)
        history = list(self.coord.maintenance.history)

        status, second = self._v2("start")
        self.assertEqual(status, 409, second)
        self.assertIn("already in maintenance", second["error"]["detail"])
        self.assertEqual(list(self.coord.maintenance.history), history)

    def test_a_pause_that_was_there_before_the_bay_survives_a_completion_from_the_other_page(
        self,
    ) -> None:
        self.coord.pause_robot(self.rid)
        status, _ = self._v1("start")
        self.assertEqual(status, 200)
        status, _ = self._v2("complete")
        self.assertEqual(status, 200)
        self.assertIn(self.rid, self.coord.paused)


class MaintenancePersistenceFailureTests(ScopeTestBase):
    """A state file that cannot be written refuses the maintenance and rolls it back."""

    def setUp(self) -> None:
        self.serve(credentials=(OPERATOR,))
        self.headers = bearer(OPERATOR.token)
        self.coord = self.server.service.coordinator
        self.rid = sorted(self.coord.robots)[0]
        self.service = self.server.service
        self.original_state_path = self.service._state_path
        # The state path's parent is a regular file, so no write can succeed there.
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        blocker = Path(tmp.name) / "not-a-directory"
        blocker.write_text("x", encoding="utf-8")
        self.service._state_path = blocker / "state.json"

    def tearDown(self) -> None:
        self.service._state_path = self.original_state_path

    def test_a_start_that_cannot_be_persisted_is_refused_and_rolled_back(self) -> None:
        status, payload = self.request(
            "POST",
            "/health/maintenance",
            {"robot_id": self.rid, "action": "start"},
            headers=self.headers,
        )
        self.assertEqual(status, 503, payload)
        self.assertNotIn(self.rid, self.coord.paused)
        self.assertFalse(self.coord.health_engine.is_in_maintenance(self.rid))
        self.assertTrue(self.coord.robots[self.rid].available)


class MaintenanceStopReasonTests(ScopeTestBase):
    """The four stop-reason cases the review of #475 raised, held here as regressions."""

    def setUp(self) -> None:
        self.serve(credentials=(OPERATOR,))
        self.headers = bearer(OPERATOR.token)
        self.coord = self.server.service.coordinator
        self.twin = self.server.service.twin
        self.rid = sorted(self.coord.robots)[0]

    def _v1(self, action: str):
        return self.request(
            "POST", "/health/maintenance", {"robot_id": self.rid, "action": action},
            headers=self.headers,
        )

    def _v2(self, action: str):
        return self.request(
            "POST", f"/v2/maintenance/{self.rid}/{action}", {}, headers=self.headers
        )

    def test_an_estop_during_the_maintenance_survives_a_completion_on_the_health_api(self) -> None:
        status, _ = self._v2("start")
        self.assertEqual(status, 200)
        status, _ = self.request("POST", "/v2/estop", {"reason": "stop"}, headers=self.headers)
        self.assertEqual(status, 200)

        status, done = self._v1("complete")
        self.assertEqual(status, 200, done)
        self.assertIn(self.rid, self.coord.paused)
        self.assertFalse(self.coord.robots[self.rid].available)

        status, _ = self.request("POST", "/v2/estop/release", {}, headers=self.headers)
        self.assertEqual(status, 200)
        self.assertNotIn(self.rid, self.coord.paused)

    def test_an_estop_before_the_maintenance_does_not_strand_the_robot(self) -> None:
        status, _ = self.request("POST", "/v2/estop", {"reason": "stop"}, headers=self.headers)
        self.assertEqual(status, 200)
        status, _ = self._v2("start")
        self.assertEqual(status, 200)
        status, _ = self.request("POST", "/v2/estop/release", {}, headers=self.headers)
        self.assertEqual(status, 200)
        self.assertIn(self.rid, self.coord.paused)

        status, done = self._v1("complete")
        self.assertEqual(status, 200, done)
        self.assertNotIn(self.rid, self.coord.paused)
        self.assertTrue(self.coord.robots[self.rid].available)

    def test_a_reset_leaves_both_pages_on_the_new_coordinator_record(self) -> None:
        before = self.coord
        self.twin.reset_simulation(robot_count=len(before.robots))
        self.coord = self.server.service.coordinator
        self.assertIsNot(self.coord, before)
        self.assertIs(self.twin.maintenance, self.coord.maintenance)

        self.rid = sorted(self.coord.robots)[0]
        status, started = self._v1("start")
        self.assertEqual(status, 200, started)
        self.assertTrue(self.twin.maintenance.is_in_maintenance(self.rid))

    def test_a_restart_keeps_the_bay_and_its_pause(self) -> None:
        status, _ = self._v2("start")
        self.assertEqual(status, 200)

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "state.json"
            save_state(self.coord, path)
            loaded = load_state(self.server.service.facility, path)

        self.assertTrue(loaded.health_engine.is_in_maintenance(self.rid))
        self.assertIn(self.rid, loaded._paused_by_maintenance)
        loaded.complete_robot_maintenance(self.rid, 1.0)
        self.assertNotIn(self.rid, loaded.paused)
        self.assertFalse(loaded.health_engine.is_in_maintenance(self.rid))


if __name__ == "__main__":
    unittest.main()
