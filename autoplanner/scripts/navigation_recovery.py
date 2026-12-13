"""Stopped known-map recovery policy for the simulated navigation runner."""

from __future__ import annotations

import math

import robotnav


class StoppedRecovery:
    """Keep motion inhibited until a new frame has fresh matches and a path."""

    def __init__(self, localizer: robotnav.GridRelocalizer, timeout: float):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("recovery timeout must be finite and positive")
        self.localizer = localizer
        self.timeout_ns = round(timeout * 1e9)
        self.tracker = robotnav.RelocalizationTracker()
        self.phase = "idle"
        self.started = 0
        self.last_motion: dict[str, int] = {}
        self.counts: dict[str, int] = {}
        self.stationary_since = 0
        self.pending_scan: robotnav.LidarScan | None = None
        self.searches = 0
        self.last_result: str | None = None

    @property
    def suspend_mapping(self) -> bool:
        return self.phase in {"stopping", "searching", "timed_out"}

    def _stop(self, now: int) -> None:
        self.phase = "stopping"
        self.stationary_since = now
        self.counts = {"odom": 0, "imu": 0}
        self.pending_scan = None
        self.last_motion.clear()
        self.tracker.reset()
        self.last_result = None

    def observe_motion(self, packet: robotnav.OdometryMeasurement | robotnav.ImuMeasurement,
                       now: int, max_age: float) -> None:
        if self.phase not in {"stopping", "searching"}:
            return
        stamp = packet.timestamp_ns
        if stamp <= self.stationary_since or not 0 <= now - stamp <= max_age * 1e9:
            return
        if isinstance(packet, robotnav.OdometryMeasurement):
            key = "odom"
            still = (packet.sample_dt > 0 and abs(packet.velocity) <= 0.06 and
                     math.hypot(packet.delta_x, packet.delta_y) <= 0.06 * packet.sample_dt and
                     abs(packet.delta_theta) <= 0.08 * packet.sample_dt)
        else:
            key = "imu"
            still = abs(packet.angular_velocity) <= 0.08
        if not still:
            self._stop(now)
            return
        last = self.last_motion.get(key)
        if last is not None and stamp <= last:
            return
        if last is not None and stamp - last > max_age * 1e9:
            self._stop(now)
            return
        self.last_motion[key] = stamp
        self.counts[key] += 1

    def advance(self, health: robotnav.LocalizationHealth, epoch: robotnav.RelocalizationEpoch,
                scan: robotnav.LidarScan | None, path_ready: bool
                ) -> robotnav.RelocalizationDecision | None:
        now = health.timestamp_ns
        if self.phase == "idle":
            # Missing startup packets and temporary dropouts alone are not
            # evidence of a wrong map frame.
            if health.status == "lost" and set(health.reasons).intersection({
                    "repeated_match_failure", "map_correction_stale",
                    "position_uncertain", "heading_uncertain"}):
                self.started = now
                self._stop(now)
            return None
        if now - self.started >= self.timeout_ns:
            self.phase = "timed_out"
            return None
        if self.phase == "verifying":
            if health.status == "tracking" and path_ready:
                self.phase = "idle"
            return None

        config = epoch.health.config
        if any(now - stamp > config.max_motion_age * 1e9 for stamp in self.last_motion.values()):
            self._stop(now)
        if min(self.counts.values()) < 3:
            return None
        if self.phase == "stopping":
            self.phase = "searching"
            self.stationary_since = max(self.last_motion.values())
        # Clock jitter can put the scan just ahead of one motion stream.
        # Retain at most one such scan while waiting for motion coverage.
        covered = min(self.last_motion.values())
        if scan is None:
            scan, self.pending_scan = self.pending_scan, None
        elif scan.timestamp_ns <= covered:
            self.pending_scan = None
        if scan and scan.timestamp_ns > covered:
            scan, self.pending_scan = self.pending_scan, scan
        if (scan is None or not self.stationary_since <= scan.timestamp_ns <= covered or
                not 0 <= now - scan.timestamp_ns <=
                min(config.max_scan_age, epoch.max_confirmation_age) * 1e9):
            return None

        # Local corrections are suspended during search, so EKF motion is
        # relative to the same frame throughout the confirmation sequence.
        result = self.localizer.localize(scan)
        self.searches += 1
        decision = self.tracker.update(
            result, timestamp_ns=scan.timestamp_ns,
            motion_pose=epoch.ekf.estimate_at(scan.timestamp_ns).state)
        self.last_result = decision.status if result.accepted else result.reason
        if decision.status == "confirmed":
            self.phase = "verifying"
            self.pending_scan = None
            self.tracker.reset()
            return decision
        return None
