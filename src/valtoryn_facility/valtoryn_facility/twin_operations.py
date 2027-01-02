"""Snapshots, maintenance and optimization of the twin.

Split out of ``twin_engine.py`` (roadmap step 4.3); the methods are unchanged.
"""
from __future__ import annotations


from typing import TYPE_CHECKING, Any

from .coordinator import FleetCoordinator, OrderState
from .dispatch import RobotState
from .optimization import analyze_warehouse
from .twin_core import (
    DEFAULT_ROBOT_CAPS,
)


if TYPE_CHECKING:
    from .twin_core import TwinEngineBase as _Host
else:  # at run time the mixin has no base: the class it is mixed into supplies everything
    _Host = object


SNAPSHOT_OMITTED_STATE: tuple[str, ...] = (
    "customer_orders",
    "inventory",
    "fulfillment_pipeline",
    "robot_health_metrics_and_service_history",
    "robot_holds_and_offline",
    "active_routes_and_charging_state",
    "replay_frames",
    "telemetry_and_event_history",
    "platform_and_intelligence_state",
)


class OperationsMixin(_Host):
    """Snapshots, maintenance and optimization, mixed into ``TwinEngine``."""

    def save_snapshot(self, name: str = "") -> dict[str, Any]:
        with self._lock:
            coord: FleetCoordinator = self.service.coordinator
            # A robot that waits for an obstacle was not stopped by a person. After the
            # restore it starts its task again, and the simulator holds it there if needed.
            sim = self.service._sim_controller
            waiting = sim._obstacle_paused if sim is not None else set()
            payload = {
                "sim_time": self.now(),
                "algorithm": self.algorithm,
                "active_scenario": self.active_scenario,
                "auto_assign": self.auto_assign,
                "global_estop": self.global_estop,
                "estop_reason": self.estop_reason,
                "robot_estops": sorted(self.robot_estops),
                "paused_robots": sorted(coord.paused - waiting),
                "maintenance_robots": sorted(
                    rid for rid in coord.robots if self.maintenance.is_in_maintenance(rid)
                ),
                "paused_before_estop": sorted(self._paused_before_estop),
                "paused_before_maintenance": sorted(self._paused_before_maintenance),
                "warehouse_dims": dict(self.warehouse_dims),
                "custom_shelves": list(self.custom_shelves),
                "robots": [
                    {"robot_id": rid, "at_node": r.at_node, "battery": r.battery}
                    for rid, r in sorted(coord.robots.items())
                ],
                "orders": [
                    {
                        "pickup_node": o.request.pickup_node,
                        "dropoff_node": o.request.dropoff_node,
                        "priority": o.request.priority,
                        "sku": self._order_sku.get(o.order_id, ""),
                    }
                    for o in coord.orders
                    if o.state in (OrderState.PENDING, OrderState.IN_PROGRESS)
                ],
                "obstacles": self.obstacles.list(),
            }
            meta = self.snapshots.save_snapshot(name, payload)
            self._log("snapshot", f"Saved snapshot '{meta['name']}' at t={meta['sim_time']}s")
            return meta

    def restore_snapshot(self, snapshot_id: str) -> dict[str, Any]:
        snap = self.snapshots.get_snapshot(snapshot_id)
        p = snap.payload
        self.reset_simulation(robot_count=max(1, len(p.get("robots", []))))
        with self.service._lock:
            with self._lock:
                self.algorithm = p.get("algorithm", "astar")
                self.active_scenario = p.get("active_scenario", "normal")
                self.auto_assign = bool(p.get("auto_assign", True))
                self.warehouse_dims = dict(p.get("warehouse_dims", self.warehouse_dims))
                self.custom_shelves = list(p.get("custom_shelves", []))
                coord: FleetCoordinator = self.service.coordinator
                coord.robots.clear()
                for r in p.get("robots", []):
                    nid = r["at_node"] if r["at_node"] in self.facility.nodes else self._next_free_spawn_node()
                    coord.robots[r["robot_id"]] = RobotState(
                        robot_id=r["robot_id"],
                        at_node=nid,
                        capabilities=dict(DEFAULT_ROBOT_CAPS),
                        available=True,
                        battery=float(r.get("battery", 0.9)),
                    )
                    self._ensure_robot_meta(r["robot_id"], float(r.get("battery", 0.9)))
                for obs in p.get("obstacles", []):
                    if obs.get("edge_ids") or obs.get("node_ids"):
                        self.add_obstacle(obs)
                if self.service._sim_controller is not None:
                    self.service._sim_controller.simulator.time = float(p.get("sim_time", 0.0))
                # Restore robot standstill states before recreating orders so stopped,
                # paused, or maintenance robots cannot be dispatched during restore.
                for rid in p.get("paused_robots", ()):
                    if rid in coord.robots:
                        coord.paused.add(rid)
                for rid in p.get("maintenance_robots", ()):
                    if rid in coord.robots:
                        self.maintenance.start_maintenance(rid, self.now())
                        coord.paused.add(rid)
                        coord.robots[rid].available = False
                for rid in p.get("robot_estops", ()):
                    if rid in coord.robots:
                        self.robot_estops.add(rid)
                        coord.paused.add(rid)
                for rid in p.get("paused_before_estop", ()):
                    if rid in coord.robots:
                        self._paused_before_estop.add(rid)
                for rid in p.get("paused_before_maintenance", ()):
                    if rid in coord.robots:
                        self._paused_before_maintenance.add(rid)
                if p.get("global_estop"):
                    self.trigger_estop(str(p.get("estop_reason") or "Restored from snapshot"))
        for o in p.get("orders", []):
            saved = o.get("sku") or ""
            known = saved in self.inventory.items
            # Under the locks, so that no tick runs before the item name is corrected.
            with self.service._lock, self._lock:
                order = self.create_v2_task(
                    pickup_node=o["pickup_node"],
                    dropoff_node=o["dropoff_node"],
                    priority=int(o.get("priority", 1)),
                    sku=saved if known else None,
                )
                if saved and not known:
                    # The reset removed this item. The task keeps its name, because a task without
                    # one takes the stock of the item at its pickup place.
                    self._order_sku[order["order_id"]] = saved
        self._log("snapshot", f"Restored snapshot '{snap.name}'")
        return {
            "restored": snap.meta(),
            "not_restored": list(SNAPSHOT_OMITTED_STATE),
            "state": self.v2_state(),
        }

    def maintenance_snapshot(self) -> dict[str, Any]:
        return self.maintenance.snapshot(sorted(self.service.coordinator.robots))

    def start_robot_maintenance(self, robot_id: str) -> dict[str, Any]:
        with self.service._lock:
            coord: FleetCoordinator = self.service.coordinator
            if robot_id not in coord.robots:
                raise KeyError(f"unknown robot {robot_id!r}")
            # One record and one pause, both kept by the coordinator (#475), so a maintenance
            # started from this panel and one started through the health API leave the robot in
            # the same state. A robot may enter the bay mid-shift, even holding an order: like an
            # operator pause it stops in place with its reservations, and completion only makes it
            # available again if it holds no order, so it can never be handed a second one.
            prof = coord.start_robot_maintenance(robot_id, self.now())
            # A robot paused only by an e-stop is not an operator's pause: the bay owns that pause,
            # so completing the maintenance releases it once the stop is cleared (#475).
            if robot_id in self.robot_estops and robot_id not in self._paused_before_estop:
                coord._paused_by_maintenance.add(robot_id)
            self._log("maintenance", f"{robot_id} entered maintenance bay", robot_id)
            return prof

    def complete_robot_maintenance(self, robot_id: str) -> dict[str, Any]:
        with self.service._lock:
            coord: FleetCoordinator = self.service.coordinator
            if robot_id not in coord.robots:
                raise KeyError(f"unknown robot {robot_id!r}")
            bay_paused = robot_id in coord._paused_by_maintenance
            prof = coord.complete_robot_maintenance(robot_id, self.now())
            # The coordinator resumes the pause the bay made, and keeps one that was there before
            # it. An e-stop that arrived during the maintenance is the twin's, so its pause goes
            # back here; one that found the robot already paused by the bay leaves no pause of its
            # own behind, so releasing it resumes the robot.
            if self.global_estop or robot_id in self.robot_estops:
                if bay_paused:
                    self._paused_before_estop.discard(robot_id)
                coord.paused.add(robot_id)
                coord.robots[robot_id].available = False
            self._log("maintenance", f"{robot_id} returned to service after maintenance", robot_id)
            return prof

    def optimization_report(self) -> dict[str, Any]:
        an = self.v2_analytics()
        avg_h = self.maintenance_snapshot()["summary"]["avg_health_score"]
        return analyze_warehouse(
            self.facility,
            self.inventory,
            self.service.coordinator.orders,
            an,
            avg_health_score=avg_h,
        )

    def apply_priority_optimization(self) -> dict[str, Any]:
        with self.service._lock:
            coord: FleetCoordinator = self.service.coordinator
            pending = [o for o in coord.orders if o.state == OrderState.PENDING]
            # Sort pending by priority desc, then oldest created_at first.
            pending.sort(key=lambda o: (-o.request.priority, o.created_at))
            coord._pending = list(pending)
            self.set_routing_algorithm("congestion_astar")
            coord.assign_pending(self.now())
            self._log("optimization", f"Applied priority optimization & congestion_astar to {len(pending)} pending task(s)")
            return {"optimized_pending": len(pending), "algorithm": self.algorithm}
