#!/usr/bin/env python3
"""Drive and record one isolated fault-acceptance scenario."""

import argparse
import json
from pathlib import Path
import threading
import time
import uuid

from geometry_msgs.msg import Twist
import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from qrs_patrol.system.safety import load_system_config


STATE_RANK = {"NORMAL": 0, "WARNING": 1, "DEGRADED": 2, "SAFE_STOP": 3}


class FaultProbe:
    def __init__(self, config, fault_id):
        self.lock = threading.RLock()
        self.config = config
        self.protocol = next(item for item in config["faults"] if item["id"] == fault_id)
        self.fault_id = fault_id
        self.health = None
        self.policy = None
        self.fault_status = None
        self.raw_command_count = 0
        self.maximum_state = "NORMAL"
        self.state_history = []
        self.safe_stop_seen = False
        self.safe_stop_first_wall = None
        self.command_publisher = rospy.Publisher(
            config["topics"]["system"]["fault_command"], String, queue_size=1, latch=True
        )
        rospy.Subscriber(
            config["topics"]["system"]["health"], String, self.health_callback, queue_size=20
        )
        rospy.Subscriber(
            config["topics"]["system"]["fault_status"],
            String,
            self.fault_callback,
            queue_size=20,
        )
        rospy.Subscriber(
            config["topics"]["raw"]["policy_status"],
            String,
            self.policy_callback,
            queue_size=20,
        )
        rospy.Subscriber(
            config["topics"]["raw"]["navigation_command"],
            Twist,
            self.command_callback,
            queue_size=20,
        )
        self.recover = rospy.ServiceProxy("/p01/system/recover", Trigger)

    def health_callback(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.health = payload
            state = str(payload.get("state", "NORMAL"))
            if state in STATE_RANK and STATE_RANK[state] > STATE_RANK[self.maximum_state]:
                self.maximum_state = state
            if not self.state_history or self.state_history[-1][1] != state:
                self.state_history.append((time.monotonic(), state))

    def fault_callback(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.fault_status = payload

    def policy_callback(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.policy = payload
            if bool(payload.get("safe_stop")):
                self.safe_stop_seen = True
                if self.safe_stop_first_wall is None:
                    self.safe_stop_first_wall = time.monotonic()

    def command_callback(self, message):
        speed = abs(message.linear.x) + abs(message.linear.y) + abs(message.angular.z)
        if speed > 0.01:
            with self.lock:
                self.raw_command_count += 1

    def wait_for(self, predicate, timeout, description):
        deadline = time.monotonic() + float(timeout)
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self.lock:
                if predicate():
                    return
            # This is deliberately a wall-clock sleep.  A simulator failure can
            # freeze /clock; using rospy.Rate here would then defeat the wall
            # timeout and leave the formal campaign blocked indefinitely.
            time.sleep(0.05)
        raise RuntimeError("timed out waiting for " + description)

    def wait_stable(self, predicate, stable_seconds, timeout, description):
        deadline = time.monotonic() + float(timeout)
        stable_since = None
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self.lock:
                healthy = bool(predicate())
            now = time.monotonic()
            if healthy:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= float(stable_seconds):
                    return
            else:
                stable_since = None
            time.sleep(0.05)
        raise RuntimeError("timed out waiting for stable " + description)

    def run(self, wall_timeout):
        navigation_fault = self.fault_id in {"road_blockage", "action_delay"}
        self.wait_for(
            lambda: self.health is not None
            and self.health.get("state") == "NORMAL"
            and not self.health.get("startup_grace_active", True)
            and self.policy is not None
            and self.policy.get("enabled", False),
            min(90.0, wall_timeout),
            "healthy unified runtime",
        )
        if navigation_fault:
            self.wait_for(
                lambda: self.health.get("patrol_state") in {"NAVIGATE", "RETRY", "RETURN"}
                and self.raw_command_count >= 3,
                45.0,
                "active navigation commands",
            )
        request_id = self.fault_id + "-" + uuid.uuid4().hex[:8]
        injected_wall = time.monotonic()
        self.command_publisher.publish(
            String(data=json.dumps({"fault_id": self.fault_id, "request_id": request_id}))
        )
        self.wait_for(
            lambda: self.fault_status is not None
            and self.fault_status.get("request_id") == request_id
            and self.fault_status.get("phase") in {"started", "effect_failed", "rejected"},
            5.0,
            "fault activation",
        )
        if self.fault_status.get("phase") in {"effect_failed", "rejected"}:
            raise RuntimeError("fault effect failed: " + str(self.fault_status.get("error")))
        expected = str(self.protocol["expected_state"])
        self.wait_for(
            lambda: self.health is not None and self.health.get("state") == expected,
            float(self.config["acceptance"]["maximum_detection_latency_seconds"]) + 2.0,
            "expected health state " + expected,
        )
        detected_wall = next(
            stamp for stamp, state in self.state_history if stamp >= injected_wall and state == expected
        )
        if expected == "SAFE_STOP":
            self.wait_for(lambda: self.safe_stop_seen, 3.0, "locomotion safe stop")
        self.wait_for(
            lambda: self.fault_status is not None
            and self.fault_status.get("request_id") == request_id
            and self.fault_status.get("phase") == "cleared",
            float(self.protocol["duration_seconds"]) + 5.0,
            "fault clearance",
        )
        if expected == "SAFE_STOP":
            self.wait_stable(
                lambda: self.health is not None and not self.health.get("issues", []),
                float(self.config["health"]["recovery"]["stable_seconds"]),
                10.0,
                "cleared health issues",
            )
            response = self.recover()
            if not response.success:
                raise RuntimeError("recovery service failed: " + response.message)
        self.wait_for(
            lambda: self.health is not None
            and self.health.get("state") == "NORMAL"
            and (expected != "SAFE_STOP" or (self.policy is not None and not self.policy.get("safe_stop"))),
            12.0,
            "normal recovered state",
        )
        final_health = dict(self.health)
        return {
            "schema_version": 1,
            "experiment_id": "P01-E16",
            "fault_id": self.fault_id,
            "request_id": request_id,
            "detected": True,
            "maximum_state": self.maximum_state,
            "expected_state": expected,
            "detection_latency_seconds": detected_wall - injected_wall,
            "safe_stop_seen": self.safe_stop_seen,
            "safe_stop_response_seconds": (
                self.safe_stop_first_wall - injected_wall
                if self.safe_stop_first_wall is not None
                else None
            ),
            "recovered": final_health.get("state") == "NORMAL",
            "recovery_attempts": int(final_health.get("recovery_attempts", 0)),
            "state_history": [
                {"wall_time": stamp, "state": state} for stamp, state in self.state_history
            ],
            "resources": final_health.get("resources", {}),
            "signal_ages_seconds": final_health.get("signal_ages_seconds", {}),
            "raw_navigation_command_count": self.raw_command_count,
        }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--fault", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--wall-timeout", type=float, default=120.0)
    arguments = parser.parse_args(rospy.myargv()[1:])
    if arguments.output.exists():
        parser.error("refusing to overwrite output: " + str(arguments.output))
    config = load_system_config(arguments.config)
    if arguments.fault not in {item["id"] for item in config["faults"]}:
        parser.error("fault is not declared by the unified system config")
    rospy.init_node("p01_e16_fault_probe", anonymous=True)
    try:
        result = FaultProbe(config, arguments.fault).run(arguments.wall_timeout)
        arguments.output.parent.mkdir(parents=True, exist_ok=True)
        arguments.output.write_text(
            json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        print(json.dumps(result, sort_keys=True))
        return 0
    except Exception as exc:
        rospy.logerr("E16 fault probe failed: %s", exc)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
