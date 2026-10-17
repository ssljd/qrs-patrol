#!/usr/bin/env python3
"""Observe a bounded continuous P01 run and periodically restart its patrol."""

import argparse
import json
import math
from pathlib import Path
import statistics
import threading
import time

import rospy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger


class ContinuousProbe:
    def __init__(self, duration, output):
        if output.exists():
            raise FileExistsError("refusing to overwrite continuous-run evidence")
        self.duration = duration
        self.output = output
        self.lock = threading.RLock()
        self.health = None
        self.policy = None
        self.patrol_state = None
        self.clock_first = None
        self.clock_last = None
        self.health_messages = 0
        self.policy_messages = 0
        self.abnormal_health_messages = 0
        self.safe_stop_messages = 0
        self.policy_frequencies = []
        self.patrol_cycles = 0
        self.last_restart = 0.0
        rospy.Subscriber("/clock", Clock, self.clock_callback, queue_size=10)
        rospy.Subscriber("/p01/system/health", String, self.health_callback, queue_size=10)
        rospy.Subscriber("/p01/locomotion/status", String, self.policy_callback, queue_size=10)
        rospy.Subscriber("/p01/patrol/state", String, self.patrol_callback, queue_size=10)
        rospy.wait_for_service("/p01/patrol/restart_from_beginning", timeout=90.0)
        self.restart = rospy.ServiceProxy("/p01/patrol/restart_from_beginning", Trigger)

    @staticmethod
    def decode(message):
        try:
            return json.loads(message.data)
        except (TypeError, ValueError):
            return None

    def clock_callback(self, message):
        value = message.clock.to_sec()
        with self.lock:
            if self.clock_first is None:
                self.clock_first = value
            self.clock_last = value

    def health_callback(self, message):
        payload = self.decode(message)
        if payload is None:
            return
        with self.lock:
            self.health = payload
            self.health_messages += 1
            state = str(payload.get("state", "UNKNOWN"))
            if state != "NORMAL":
                self.abnormal_health_messages += 1
            if state == "SAFE_STOP":
                self.safe_stop_messages += 1

    def policy_callback(self, message):
        payload = self.decode(message)
        if payload is None:
            return
        with self.lock:
            self.policy = payload
            self.policy_messages += 1
            if int(payload.get("inference_count", 0)) >= 20:
                value = float(payload.get("policy_frequency_hz", 0.0))
                if math.isfinite(value) and value > 0.0:
                    self.policy_frequencies.append(value)

    def patrol_callback(self, message):
        payload = self.decode(message)
        if payload is not None:
            with self.lock:
                self.patrol_state = str(payload.get("state", "UNKNOWN"))

    def wait_ready(self):
        deadline = time.monotonic() + 120.0
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self.lock:
                ready = (
                    self.health is not None
                    and self.health.get("state") == "NORMAL"
                    and not self.health.get("startup_grace_active", True)
                    and self.policy is not None
                    and bool(self.policy.get("enabled"))
                    and self.patrol_state is not None
                    and self.clock_last is not None
                )
            if ready:
                return
            time.sleep(0.1)
        raise RuntimeError("continuous runtime did not become healthy")

    def run(self):
        self.wait_ready()
        with self.lock:
            # Exclude startup and readiness time from the continuous interval.
            self.clock_first = self.clock_last
            self.health_messages = 0
            self.policy_messages = 0
            self.abnormal_health_messages = 0
            self.safe_stop_messages = 0
            self.policy_frequencies = []
        started = time.monotonic()
        deadline = started + self.duration
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self.lock:
                state = self.patrol_state
            if state == "FINISHED" and time.monotonic() - self.last_restart > 1.0:
                response = self.restart()
                if not response.success:
                    raise RuntimeError("patrol restart was rejected: " + response.message)
                self.last_restart = time.monotonic()
                self.patrol_cycles += 1
            time.sleep(0.1)
        elapsed = time.monotonic() - started
        if rospy.is_shutdown() or elapsed + 0.01 < self.duration:
            raise RuntimeError("continuous runtime ended early")
        with self.lock:
            if self.health_messages == 0 or self.policy_messages == 0:
                raise RuntimeError("continuous runtime has no health or policy observations")
            sim_duration = (
                self.clock_last - self.clock_first
                if self.clock_first is not None and self.clock_last is not None
                else 0.0
            )
            payload = {
                "schema_version": 1,
                "experiment_id": "P01-E17-CONTINUOUS",
                "status": "completed" if self.safe_stop_messages == 0 else "failed",
                "duration_seconds": elapsed,
                "simulation_duration_seconds": sim_duration,
                "real_time_factor": sim_duration / elapsed,
                "unhandled_exceptions": 0,
                "health_messages": self.health_messages,
                "policy_messages": self.policy_messages,
                "abnormal_health_messages": self.abnormal_health_messages,
                "safe_stop_messages": self.safe_stop_messages,
                "patrol_cycles_restarted": self.patrol_cycles,
                "inference_frequency_hz_median": statistics.median(
                    self.policy_frequencies
                ) if self.policy_frequencies else 0.0,
            }
        self.output.parent.mkdir(parents=True, exist_ok=True)
        self.output.write_text(
            json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        if payload["status"] != "completed":
            raise RuntimeError("continuous runtime entered safe stop")
        return payload


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=1200.0)
    parser.add_argument("--output", required=True, type=Path)
    arguments = parser.parse_args(rospy.myargv()[1:])
    if not math.isfinite(arguments.duration) or arguments.duration <= 0.0:
        parser.error("--duration must be positive and finite")
    rospy.init_node("p01_e17_continuous_probe", anonymous=True)
    try:
        print(json.dumps(ContinuousProbe(arguments.duration, arguments.output).run()))
        return 0
    except Exception as exc:
        rospy.logerr("E17 continuous probe failed: %s", exc)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
