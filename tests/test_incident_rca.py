#!/usr/bin/env python3
"""Tests for telemetry validation, 5-state health evaluation, statistical anomaly
detection, incident correlation / RCA, and PredictiveAlertManager integration."""
from __future__ import annotations

import math
import random
import unittest

from valtoryn_facility.incident_rca import (
    IncidentEvent,
    RobotTelemetrySample,
    UnifiedHealthState,
    correlate_incident_root_cause,
    detect_statistical_anomalies,
    evaluate_robot_health,
    validate_telemetry_sample,
)
from valtoryn_facility.reliability_alerts import AlertSeverity, PredictiveAlertManager


class TelemetryAndHealthTests(unittest.TestCase):
    def test_invalid_telemetry_is_rejected(self) -> None:
        bad = RobotTelemetrySample(
            robot_id="",
            timestamp=math.nan,
            battery_pct=150.0,
            nav_failure_rate=-0.2,
            error_count_window=-1,
        )
        errs = validate_telemetry_sample(bad)
        self.assertGreaterEqual(len(errs), 5)
        with self.assertRaises(ValueError):
            evaluate_robot_health(bad)

    def test_all_five_health_states_deterministic(self) -> None:
        self.assertEqual(
            evaluate_robot_health(RobotTelemetrySample("r1", 1.0, connected=False))["state"],
            UnifiedHealthState.OFFLINE.value,
        )
        self.assertEqual(
            evaluate_robot_health(
                RobotTelemetrySample("r1", 1.0, battery_pct=90.0, comms_latency_ms=40.0, nav_failure_rate=0.0, task_success_rate=1.0)
            )["state"],
            UnifiedHealthState.HEALTHY.value,
        )
        self.assertEqual(
            evaluate_robot_health(
                RobotTelemetrySample("r1", 1.0, battery_pct=55.0, comms_latency_ms=250.0, nav_failure_rate=0.20, task_success_rate=0.85, error_count_window=1)
            )["state"],
            UnifiedHealthState.DEGRADED.value,
        )
        self.assertEqual(
            evaluate_robot_health(
                RobotTelemetrySample("r1", 1.0, battery_pct=25.0, comms_latency_ms=600.0, nav_failure_rate=0.35, task_success_rate=0.65, error_count_window=3)
            )["state"],
            UnifiedHealthState.WARNING.value,
        )
        crit = evaluate_robot_health(
            RobotTelemetrySample("r1", 1.0, battery_pct=8.0, comms_latency_ms=900.0, nav_failure_rate=0.70, task_success_rate=0.30, error_count_window=5)
        )
        self.assertEqual(crit["state"], UnifiedHealthState.CRITICAL.value)
        self.assertGreaterEqual(len(crit["reasons"]), 3)


class AnomalyAndRcaTests(unittest.TestCase):
    def test_zscore_anomaly_detection_and_small_sample_guard(self) -> None:
        small = detect_statistical_anomalies([1.0, 2.0, 100.0], metric_name="latency_ms", min_samples=5)
        self.assertFalse(small["data_sufficient"])
        self.assertEqual(small["anomalies"], [])

        series = [10.0, 10.2, 9.8, 10.1, 9.9, 10.0, 10.3, 9.7, 10.0, 10.1, 10.2, 45.0]
        res = detect_statistical_anomalies(series, metric_name="mission_duration_s", z_threshold=2.5)
        self.assertTrue(res["data_sufficient"])
        self.assertEqual(len(res["anomalies"]), 1)
        self.assertEqual(res["anomalies"][0]["direction"], "high")

    def test_anomaly_short_lists_and_original_index(self) -> None:
        # One outlier in 5..10 values: a mean/std z-score cannot reach the
        # old 2.5 limit below 8 samples, so with the default limit every
        # length must still flag only the outlier.
        base = [10.0, 10.2, 9.8, 10.1, 9.9, 10.0, 10.2, 9.8, 10.1]
        for n in range(5, 11):
            with self.subTest(n=n):
                res = detect_statistical_anomalies(
                    base[: n - 1] + [100.0], metric_name="latency_ms"
                )
                self.assertTrue(res["data_sufficient"])
                self.assertEqual([a["index"] for a in res["anomalies"]], [n - 1])
                self.assertEqual(res["anomalies"][0]["direction"], "high")

        # The issue's example, plus no-outlier, equal, and jitter cases.
        res = detect_statistical_anomalies([1.0, 1.0, 1.0, 1.0, 1000.0], metric_name="m")
        self.assertEqual([a["index"] for a in res["anomalies"]], [4])
        self.assertEqual(
            detect_statistical_anomalies(
                [10.0, 10.2, 9.8, 10.1, 9.9, 10.0], metric_name="m"
            )["anomalies"],
            [],
        )
        self.assertEqual(
            detect_statistical_anomalies([7.0] * 6, metric_name="m")["anomalies"], []
        )
        self.assertEqual(
            detect_statistical_anomalies(
                [10.0, 10.0, 10.0, 10.0, 10.1], metric_name="m"
            )["anomalies"],
            [],
        )

        # Non-finite values are skipped without shifting reported indices.
        res = detect_statistical_anomalies(
            [math.nan, 1.0, 1.0, math.inf, 1.0, 1.0, 1000.0], metric_name="m"
        )
        self.assertEqual(res["sample_count"], 5)
        self.assertEqual([a["index"] for a in res["anomalies"]], [6])

    def test_anomaly_mad_zero_scale_and_false_alarm_rate(self) -> None:
        # MAD = 0 must not depend on the unit, and two equal spikes in a
        # short list must not hide each other.
        res = detect_statistical_anomalies([0.001] * 9 + [0.01], metric_name="m")
        self.assertEqual([a["index"] for a in res["anomalies"]], [9])
        res = detect_statistical_anomalies([1.0, 1.0, 1.0, 100.0, 100.0], metric_name="m")
        self.assertEqual([a["index"] for a in res["anomalies"]], [3, 4])

        # Finite values near the float limit must not overflow the median.
        res = detect_statistical_anomalies([1e308] * 6, metric_name="m")
        self.assertEqual(res["median"], 1e308)
        self.assertEqual(res["mad"], 0.0)
        self.assertEqual(res["anomalies"], [])

        # Seeded false-alarm count on outlier-free normal data at the
        # default limit: at the old 2.5 limit roughly a third of these
        # lists were flagged; the default must stay in low single digits.
        for n in (8, 20):
            rng = random.Random(20270102)
            trials = 2000
            flagged = sum(
                bool(
                    detect_statistical_anomalies(
                        [rng.gauss(100.0, 5.0) for _ in range(n)], metric_name="m"
                    )["anomalies"]
                )
                for _ in range(trials)
            )
            self.assertLess(flagged / trials, 0.05, f"n={n}: {flagged}/{trials} flagged")

    def test_incident_correlation_never_claims_certain_root_cause(self) -> None:
        events = [
            IncidentEvent(10.0, "battery", "amr_01", "battery dropped below 20%"),
            IncidentEvent(42.0, "comms", "amr_01", "packet loss spike"),
            IncidentEvent(48.0, "comms", "amr_01", "heartbeat timeout"),
            IncidentEvent(55.0, "navigation", "amr_01", "Nav2 abort"),
            IncidentEvent(5.0, "comms", "amr_02", "unrelated robot"),
        ]
        rca = correlate_incident_root_cause(events, incident_time=60.0, robot_id="amr_01", window_s=50.0)
        self.assertEqual(rca["correlated_event_count"], 4)
        self.assertEqual(rca["contributing_factors"][0]["category"], "comms")
        for f in rca["contributing_factors"]:
            self.assertEqual(f["certainty"], "contributing_factor_candidate")

    def test_alert_manager_deduplicates_storms(self) -> None:
        mgr = PredictiveAlertManager(dedup_cooldown_s=60.0)
        a1, created1 = mgr.raise_alert("amr_01", "NAV_DEGRADED", AlertSeverity.HIGH, "nav failure rate high", 10.0)
        a2, created2 = mgr.raise_alert("amr_01", "NAV_DEGRADED", AlertSeverity.HIGH, "nav failure rate high", 15.0)
        self.assertTrue(created1)
        self.assertFalse(created2)
        assert a1 is not None and a2 is not None
        self.assertEqual(a1.alert_id, a2.alert_id)
        self.assertEqual(a2.occurrences, 2)


if __name__ == "__main__":
    unittest.main()
