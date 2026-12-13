"""End-to-end known-map recovery and stopped-state regression scenarios."""

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "autoplanner" / "scripts"))
from benchmark_relocalization import scenarios
from simulate_sensor_navigation import build_parser, run


class NavigationRecoveryTests(unittest.TestCase):
    def scenario(self, *extra, room=0):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "room.txt"
            path.write_text("\n".join(scenarios()[room][1]) + "\n")
            args = build_parser().parse_args([
                "--map", str(path), "--output", str(Path(tmp) / "trace.json"),
                "--start", "9", "6", "--goal", "13", "6", "--steps", "70",
                "--obstacle", "2", "2", "--obstacle-speed", "0",
                "--initial-estimate-offset", "-7", "1", "-0.7",
                "--auto-relocalize", "--latency-steps", "2", "--drop-probability", "0",
                "--scan-match-every", "1", "--match-failures-before-lost", "2",
                "--sensor-range", "25", "--ray-step", "0.05", *extra])
            return run(args)

    def test_stationary_recovery_rebuilds_path_before_motion(self):
        result = self.scenario()
        self.assertTrue(result["goal_reached"])
        transition, = result["recovery_transitions"]
        self.assertEqual(transition["discarded_packets"], 6)
        trace = result["trace"]
        self.assertGreater(trace[0]["position_error"], 7.0)
        switch = next(row for row in trace if row["recovery"]["epoch"] == 1)
        self.assertLess(switch["position_error"], 0.1)
        self.assertEqual(switch["recovery"]["searches"], 3)
        self.assertEqual(switch["path_length"], 0)
        self.assertEqual(switch["tracks"], [])
        self.assertEqual(switch["pending_packets"], 0)
        moved = next(row for row in trace if row["command"]["velocity"] > 0)
        self.assertEqual(moved["recovery"]["epoch"], 1)
        self.assertEqual(moved["localization_health"]["status"], "tracking")
        self.assertGreaterEqual(moved["localization_health"]["consecutive_successes"], 2)
        self.assertGreater(moved["path_length"], 1)
        for row in trace:
            if row["recovery"]["phase"] != "idle":
                self.assertTrue(row["safe_stop"])
                self.assertEqual(row["command"], {"velocity": 0.0, "steering": 0.0})
        self.assertEqual(result["accepted_motion_packets"], 2 * result["lidar_packets"])

    def test_delayed_scans_with_jitter_and_packet_loss(self):
        result = self.scenario("--timestamp-jitter-ns", "1000000", "--drop-probability", "0.05")
        self.assertGreater(result["dropped_packets"], 0)
        self.assertTrue(result["goal_reached"])
        transition, = result["recovery_transitions"]
        boundary = transition["start_timestamp_ns"]
        fresh_matches = [match for row in result["trace"] if row["recovery"]["epoch"] == 1
                         for match in row["scan_matches"]]
        self.assertTrue(fresh_matches)
        self.assertTrue(all(match["timestamp_ns"] > boundary for match in fresh_matches))

    def test_persistent_rotation_signal_blocks_global_search_and_latches_timeout(self):
        result = self.scenario("--imu-gyro-bias", "0.4", "--steps", "18",
                               "--recovery-timeout", "1")
        self.assertEqual(result["recovery_phase"], "timed_out")
        self.assertFalse(result["recovery_transitions"])
        self.assertEqual(result["trace"][-1]["recovery"]["searches"], 0)
        self.assertTrue(all(row["safe_stop"] for row in result["trace"]))

    def test_ambiguous_rooms_never_resume(self):
        result = self.scenario("--start", "15", "6", "--goal", "18", "6",
                               "--steps", "16", "--recovery-timeout", "0.85", room=1)
        self.assertEqual(result["recovery_phase"], "timed_out")
        self.assertFalse(result["recovery_transitions"])
        self.assertIn("ambiguous", {row["recovery"]["result"] for row in result["trace"]})
        self.assertTrue(all(row["command"]["velocity"] == 0 for row in result["trace"]))

    def test_recovery_requires_map_matching_and_health(self):
        for flags in [("--localization", "dead_reckoning"), ("--no-localization-health",)]:
            with self.assertRaisesRegex(ValueError, "requires scan matching"):
                self.scenario(*flags)


if __name__ == "__main__":
    unittest.main()
