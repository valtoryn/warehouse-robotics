"""Which inbound VDA 5050 orders can be executed as sent.

The gateway executes a whole order as one route to its last node. It therefore accepts
only orders it can carry out exactly: known nodes, everything released, no updates.
Anything else is refused, because driving part of it would be a different order.
"""
from __future__ import annotations

from collections.abc import Sequence
from typing import Any

from .facility_model import FacilityMap


def structure_problem(document: dict[str, Any]) -> str | None:
    """Minimal structural check, for when the JSON schema or ``jsonschema`` is missing."""
    if not isinstance(document.get("orderId"), str) or not document["orderId"]:
        return "'orderId' must be a non-empty string"
    nodes = document.get("nodes")
    if not isinstance(nodes, list) or not all(
        isinstance(n, dict) and isinstance(n.get("nodeId"), str) for n in nodes
    ):
        return "'nodes' must be a list of objects with a string 'nodeId'"
    return None


def order_problem(
    document: dict[str, Any],
    facility: FacilityMap,
    robot_at_node: str | None = None,
) -> str | None:
    """Why a well-formed order cannot be executed, or None."""
    nodes = document.get("nodes") or []
    node_ids = [str(n.get("nodeId", "")) for n in nodes]
    # Never silently drop nodes: that would map pickup/dropoff onto the wrong places.
    unknown = [n for n in node_ids if n not in facility.nodes]
    if unknown:
        return f"node(s) {unknown} not in the facility map"
    if not document.get("orderId") or not node_ids:
        return "need an orderId and at least one node"
    # A robot may drive only the released base; the horizon is a preview (R10, gap G3).
    # Stopping at the end of the base and continuing on an update is not implemented.
    waiting = [i for i, n in zip(node_ids, nodes) if n.get("released") is not True]
    waiting += [
        str(e.get("edgeId", "")) for e in document.get("edges") or [] if e.get("released") is not True
    ]
    if waiting:
        return f"{waiting} not released; orders with a horizon are not supported"
    if len(node_ids) == 1 and nodes[0].get("actions"):
        return "INVALID_ORDER_ACTION: node actions are not supported"
    if len(node_ids) == 1 and robot_at_node != node_ids[0]:
        return (
            f"START_NODE_OUT_OF_RANGE: robot is at {robot_at_node!r}, "
            f"not the single node {node_ids[0]!r}"
        )
    return None


def order_sequence_ids(
    document: dict[str, Any],
) -> tuple[dict[str, int], dict[str, int]]:
    """Return the node and edge sequenceId maps from a received order."""
    nodes = {
        str(node["nodeId"]): int(node["sequenceId"])
        for node in document.get("nodes") or []
    }
    edges = {
        str(edge["edgeId"]): int(edge["sequenceId"])
        for edge in document.get("edges") or []
    }
    return nodes, edges


def state_sequence_states(
    route_nodes: Sequence[str],
    route_edges: Sequence[str],
    route_idx: int,
    at_node: str,
    node_seqs: dict[str, int],
    edge_seqs: dict[str, int],
) -> tuple[list[tuple[str, int, bool]], list[tuple[str, int, bool]], int]:
    """Build state node/edge triples sharing the order's sequenceId values."""
    node_states = [
        (nid, node_seqs.get(nid, 2 * idx), True)
        for idx, nid in enumerate(route_nodes)
        if idx >= route_idx
    ]
    edge_states = [
        (eid, edge_seqs.get(eid, 2 * idx + 1), True)
        for idx, eid in enumerate(route_edges)
        if idx >= route_idx
    ]
    # Without a received order the numbers follow the route; without a route there are none.
    fallback = 2 * route_idx if route_nodes else 0
    return node_states, edge_states, node_seqs.get(at_node, fallback)
