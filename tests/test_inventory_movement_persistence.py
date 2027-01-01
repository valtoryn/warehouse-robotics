#!/usr/bin/env python3
"""Regression tests for persistent stock movement identifiers."""
from __future__ import annotations

import sqlite3
import tempfile
import unittest
from pathlib import Path

from valtoryn_facility.inventory import InventoryManager, StockMovement


class InventoryMovementPersistenceTests(unittest.TestCase):
    def test_sequence_resumes_after_reopening_more_than_200_movements(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            db_path = Path(temp_dir) / "inventory.sqlite"
            manager = InventoryManager(db_path=db_path)
            for number in range(1, 302):
                movement = manager.record_delivery_verification(
                    order_id=f"order-{number}",
                    robot_id="amr-01",
                    dropoff_node="pick_1",
                    timestamp=float(number),
                )
                self.assertIsNotNone(movement)
            manager.close()

            reopened = InventoryManager(db_path=db_path)
            self.addCleanup(reopened.close)
            self.assertEqual(len(reopened.movements), 200)

            next_movement = reopened.record_delivery_verification(
                order_id="order-302",
                robot_id="amr-01",
                dropoff_node="pick_1",
                timestamp=302.0,
            )
            self.assertIsNotNone(next_movement)
            self.assertEqual(next_movement.movement_id, "MOV-00302")

            row_count = reopened._conn.execute(
                "SELECT COUNT(*) FROM inventory_movements"
            ).fetchone()[0]
            self.assertEqual(row_count, 302)
            original = reopened._conn.execute(
                "SELECT order_id FROM inventory_movements WHERE movement_id = ?",
                ("MOV-00201",),
            ).fetchone()
            self.assertEqual(original[0], "order-201")

    def test_sequence_uses_numeric_suffix_above_99999(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            db_path = Path(temp_dir) / "inventory.sqlite"
            manager = InventoryManager(db_path=db_path)
            manager._record_movement(
                StockMovement(
                    movement_id="MOV-100000",
                    timestamp=1.0,
                    sku="SKU-101",
                    movement_type="TEST",
                    delta=0,
                    quantity_after=42,
                )
            )
            manager.close()

            reopened = InventoryManager(db_path=db_path)
            self.addCleanup(reopened.close)
            next_movement = reopened.record_delivery_verification(
                order_id="after-large-id",
                robot_id="amr-01",
                dropoff_node="pick_1",
                timestamp=2.0,
            )
            self.assertIsNotNone(next_movement)
            self.assertEqual(next_movement.movement_id, "MOV-100001")

    def test_duplicate_movement_id_does_not_replace_existing_ledger_entry(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            db_path = Path(temp_dir) / "inventory.sqlite"
            manager = InventoryManager(db_path=db_path)
            self.addCleanup(manager.close)
            original = StockMovement(
                movement_id="MOV-00001",
                timestamp=1.0,
                sku="SKU-101",
                movement_type="TEST",
                delta=1,
                quantity_after=43,
                order_id="original-order",
            )
            manager._record_movement(original)

            duplicate = StockMovement(
                movement_id="MOV-00001",
                timestamp=2.0,
                sku="SKU-101",
                movement_type="TEST",
                delta=99,
                quantity_after=141,
                order_id="replacement-order",
            )
            with self.assertRaises(sqlite3.IntegrityError):
                manager._record_movement(duplicate)

            stored = manager._conn.execute(
                "SELECT order_id, quantity_after FROM inventory_movements WHERE movement_id = ?",
                ("MOV-00001",),
            ).fetchone()
            self.assertEqual(stored, ("original-order", 43))
            self.assertEqual(
                [movement.movement_id for movement in manager.movements],
                ["MOV-00001"],
            )


if __name__ == "__main__":
    unittest.main()
