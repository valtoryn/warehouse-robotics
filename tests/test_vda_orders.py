#!/usr/bin/env python3
"""Which VDA 5050 orders the gateway accepts (audit findings VDA-02 and PY-07)."""
from __future__ import annotations

import unittest

from tests.test_vda_mqtt import FakeMqtt, make_gateway
from valtoryn_facility.exporters import to_vda5050_order
from valtoryn_facility.vda_mqtt import VdaMqttGateway, order_topic

ROUTE = ["pick_1", "west_n", "aisle_w_n"]


class GatewayOrderTests(unittest.TestCase):
    def setUp(self) -> None:
        self.gateway, self.client, self.service = make_gateway()
        self.errors: list[str] = []
        self.gateway._on_error = self.errors.append
        self.gateway.connect("broker", 1883)

    def send(self, order: dict, serial: str = "AMR-001") -> None:
        self.client.inject(order_topic("valtoryn", serial), order)

    def order(self, **overrides) -> dict:
        document = to_vda5050_order(self.service.facility, "o-1", ROUTE)
        document.update(overrides)
        return document

    def accepted(self) -> list[tuple[str, str]]:
        return [(o["order_id"], o["dropoff_node"]) for o in self.service.orders()]


class SequenceIdTests(GatewayOrderTests):
    def test_state_reports_the_sequence_ids_from_the_received_order(self) -> None:
        order = self.order()
        for node, sequence in zip(order["nodes"], (10, 12, 14)):
            node["sequenceId"] = sequence
        for edge, sequence in zip(order["edges"], (11, 13)):
            edge["sequenceId"] = sequence
        self.send(order)
        self.service.dispatch({})
        state = self.gateway.build_state_from_coordinator("amr_01")
        self.assertEqual(
            [n["sequenceId"] for n in state["nodeStates"]], [10, 12, 14]
        )
        self.assertEqual(
            [e["sequenceId"] for e in state["edgeStates"]], [11, 13]
        )
        self.assertEqual(state["lastNodeSequenceId"], 10)

    def test_the_last_sequence_id_stays_after_the_order_is_complete(self) -> None:
        self.send(self.order())
        self.service.dispatch({})
        coordinator = self.service.coordinator
        for index, node_id in enumerate(ROUTE[1:], start=1):
            coordinator.advance_to("amr_01", node_id, t=float(index))
            state = self.gateway.build_state_from_coordinator("amr_01")
            self.assertEqual((state["lastNodeId"], state["lastNodeSequenceId"]), (node_id, 2 * index))
        coordinator.complete_route("amr_01", t=3.0)
        state = self.gateway.build_state_from_coordinator("amr_01")
        self.assertEqual((state["lastNodeId"], state["lastNodeSequenceId"]), ("aisle_w_n", 4))

    def test_an_order_without_a_sequence_id_is_not_queued(self) -> None:
        self.gateway._order_schema = None  # the schema check is optional
        order = self.order()
        del order["nodes"][1]["sequenceId"]
        self.send(order)
        self.assertEqual(self.accepted(), [])
        self.assertEqual(len(self.errors), 1)

    def test_an_order_from_the_api_counts_the_last_node_too(self) -> None:
        body = {
            "order_id": "http-1", "task_type": "move", "robot_id": "amr_01",
            "pickup_node": ROUTE[0], "dropoff_node": ROUTE[-1],
            "required_capabilities": ["navigation.autonomous"],
        }
        self.service.submit_order(body, "key-1")
        self.service.dispatch({})
        self.service.coordinator.advance_to("amr_01", "west_n", t=1.0)
        state = self.gateway.build_state_from_coordinator("amr_01")
        self.assertEqual([n["sequenceId"] for n in state["nodeStates"]], [2, 4])
        self.assertEqual((state["lastNodeId"], state["lastNodeSequenceId"]), ("west_n", 2))


class ReleasedBaseTests(GatewayOrderTests):
    def test_a_fully_released_order_is_accepted(self) -> None:
        self.send(self.order())
        self.assertEqual((self.accepted(), self.errors), ([("o-1", "aisle_w_n")], []))

    def test_an_order_with_a_horizon_is_refused(self) -> None:
        self.send(to_vda5050_order(self.service.facility, "o-1", ROUTE, released_count=2))
        self.assertEqual(self.accepted(), [])
        self.assertEqual(len(self.errors), 1)
        self.assertIn("aisle_w_n", self.errors[0])
        self.assertIn("not released", self.errors[0])

    def test_an_unreleased_edge_is_refused_too(self) -> None:
        order = self.order()
        order["edges"][-1]["released"] = False
        self.send(order)
        self.assertEqual(self.accepted(), [])
        self.assertIn("not released", self.errors[0])


class OrderIdentityTests(GatewayOrderTests):
    def test_the_same_message_twice_is_one_order(self) -> None:
        self.send(self.order())
        self.send(self.order())
        self.assertEqual((len(self.accepted()), self.errors), (1, []))

    def test_an_update_is_refused_and_its_id_is_not_reported_as_accepted(self) -> None:
        self.send(self.order())
        self.send(self.order(orderUpdateId=1))
        self.assertEqual(len(self.accepted()), 1)
        self.assertIn("update", self.errors[0])
        self.assertEqual(self.gateway.build_state_from_coordinator("amr_01")["orderUpdateId"], 0)

    def test_a_restarted_gateway_does_not_accept_an_update_as_a_replay(self) -> None:
        self.send(self.order())
        restarted = VdaMqttGateway(self.service.facility, self.service, {"amr_01": "AMR-001"},
                                   client=FakeMqtt(), on_error=self.errors.append)
        restarted._default_order_handler("amr_01", self.order())
        self.assertEqual(self.errors, [])  # the same message is still a replay
        restarted = VdaMqttGateway(self.service.facility, self.service, {"amr_01": "AMR-001"},
                                   client=FakeMqtt(), on_error=self.errors.append)
        restarted._default_order_handler("amr_01", self.order(orderUpdateId=1))
        self.assertEqual((len(self.accepted()), len(self.errors)), (1, 1))

    def test_the_same_order_id_for_a_second_robot_is_refused_not_swallowed(self) -> None:
        self.send(self.order())
        self.send(self.order(serialNumber="AMR-002"), serial="AMR-002")
        self.assertEqual(len(self.accepted()), 1)
        self.assertEqual(len(self.errors), 1)
        self.assertIn("amr_01", self.errors[0])


class SingleNodeTests(GatewayOrderTests):
    def single_node_order(self, node_id: str) -> dict:
        return to_vda5050_order(self.service.facility, "o-1", [node_id])

    def test_a_single_node_order_completes_without_driving_when_robot_is_there(self) -> None:
        self.send(self.single_node_order("pick_1"))
        self.assertEqual(self.errors, [])
        self.assertEqual(self.accepted(), [("o-1", "pick_1")])
        self.service.dispatch({})
        self.assertEqual(self.service.order("o-1")["state"], "COMPLETED")
        state = self.gateway.build_state_from_coordinator("amr_01")
        self.assertEqual(state["orderId"], "o-1")
        self.assertFalse(state["driving"])
        self.assertEqual(state["lastNodeId"], "pick_1")
        self.assertEqual(state["nodeStates"], [])
        self.assertEqual(state["edgeStates"], [])

    def test_a_single_node_order_is_refused_when_robot_is_elsewhere(self) -> None:
        self.send(self.single_node_order("pick_2"))
        self.assertEqual(self.accepted(), [])
        self.assertEqual(len(self.errors), 1)
        self.assertIn("START_NODE_OUT_OF_RANGE", self.errors[0])
        self.assertEqual(self.gateway.build_state_from_coordinator("amr_01")["orderId"], "")

    def test_a_single_node_order_with_an_action_is_refused(self) -> None:
        order = self.single_node_order("pick_1")
        order["nodes"][0]["actions"] = [
            {"actionId": "a-1", "actionType": "pick", "blockingType": "HARD"}
        ]
        self.send(order)
        self.assertEqual(self.accepted(), [])
        self.assertEqual(len(self.errors), 1)
        self.assertIn("INVALID_ORDER_ACTION", self.errors[0])


if __name__ == "__main__":
    unittest.main()
