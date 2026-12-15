# Prøver meldingene, SQLite-lagringen og persontellingen uten tilkoblet utstyr.

import io
import json
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory

from camera.counting import HysteresisTracker, median_count
from logger import mqtt_logger


class LoggerTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.db = mqtt_logger.open_database(Path(directory.name) / "test.sqlite3")
        self.addCleanup(self.db.close)
        self.message = {
            "device_id": "esp01", "boot_id": 1, "seq": 1, "uptime_ms": 62000,
            "firmware_version": "p4-mqtt-6", "uptime_ref": "read",
            "sensor_id": "pir01", "unit": "binary", "type": "measurement", "value": 1,
        }

    def store(self):
        return mqtt_logger.store_message(
            self.db, "presence/sensors/pir01", json.dumps(self.message).encode(),
            "2026-11-15T09:00:00.000+00:00",
        )

    def test_duplicate_delivery(self):
        self.assertTrue(self.store()["_inserted"])
        self.assertFalse(self.store()["_inserted"])
        rows = self.db.execute("SELECT payload_json, value_json FROM messages").fetchall()
        self.assertEqual(len(rows), 1)
        payload, value = rows[0]
        self.assertNotIn("value", json.loads(payload))
        self.assertEqual(mqtt_logger.full_payload(payload, value), self.message)
        full = self.db.execute("SELECT payload_json FROM messages_full").fetchone()[0]
        self.assertEqual(json.loads(full), self.message)

    def test_sensor_error_keeps_null(self):
        self.message.update(type="sensor_status", uptime_ref="status", error="startup_failed", value=None)
        self.store()
        payload, value = self.db.execute("SELECT payload_json, value_json FROM messages").fetchone()
        self.assertIsNone(value)
        self.assertEqual(json.loads(payload), self.message)

    def test_invalid_measurement_is_saved_separately(self):
        self.message["value"] = 2
        output = io.StringIO()
        with redirect_stdout(output):
            self.assertIsNone(self.store())
        error = self.db.execute("SELECT error FROM rejected_messages").fetchone()[0]
        self.assertEqual(error, "Binær måling må være 0 eller 1")
        self.assertEqual(output.getvalue(), f"Avvist ugyldig melding: {error}\n")
        self.assertIsNone(self.db.execute("SELECT 1 FROM messages").fetchone())

    def test_tof_sizes_and_missing_cell(self):
        for size in (4, 8):
            with self.subTest(size=size):
                raw = [[500] * size for _ in range(size)]
                values = [row.copy() for row in raw]
                raw[0][0] = 65535
                values[0][0] = None
                data = dict(rows=size, cols=size, valid_cells=size**2 - 1, raw_mm=raw)
                mqtt_logger.validate_matrix(data, values, "tof01")
                raw[0][1] = 501
                with self.assertRaisesRegex(ValueError, "raw_mm stemmer ikke"):
                    mqtt_logger.validate_matrix(data, values, "tof01")


class CountingTests(unittest.TestCase):
    def test_upper_median(self):
        self.assertEqual(median_count([]), 0)
        self.assertEqual(median_count([2, 0, 0, 1]), 1)

    def test_weak_detection_only_maintains_existing_track(self):
        tracker = HysteresisTracker()
        weak = [0, 0, 1, 1, 0.25]
        strong = [0, 0, 1, 1, 0.5]
        self.assertEqual(tracker.update(0, [weak]), [])
        tracks = tracker.update(0.1, [strong, strong])
        self.assertEqual(len(tracks), 1)
        self.assertEqual(tracker.update(0.2, [weak])[0].id, tracks[0].id)
        self.assertEqual(tracker.update(1.3, []), [])

    def test_fast_confirmation(self):
        tracker = HysteresisTracker(confirm_window=3.0)
        box = [0, 0, 1, 1, 0.9]
        self.assertEqual(tracker.update(0, [box]), [])
        self.assertEqual(len(tracker.update(0.5, [box])), 1)
