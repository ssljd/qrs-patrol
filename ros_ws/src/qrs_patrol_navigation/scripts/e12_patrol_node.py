#!/usr/bin/env python3
"""P01 E12 fixed-route patrol state machine for the E11 M0 navigation chain."""

from __future__ import annotations

from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time
from typing import Any, Dict, Mapping, Optional

from qrs_patrol.patrol_state_machine import (
    build_mission_summary,
    compute_guidance,
    load_json,
    load_route,
    new_progress,
    normalize_angle,
    restore_progress,
    write_json,
)


class PatrolNode:
    def __init__(self) -> None:
        import rospy
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
        from std_msgs.msg import String
        from std_srvs.srv import Empty, Trigger

        route_path = Path(rospy.get_param("~route"))
        self.progress_path = Path(rospy.get_param("~progress_file"))
        self.event_log_path = Path(rospy.get_param("~event_log"))
        self.summary_path = Path(rospy.get_param("~summary_file"))
        start_mode = str(rospy.get_param("~start_mode", "start"))
        self.navigation_backend = str(
            rospy.get_param("~navigation_backend", "direct")
        )
        if self.navigation_backend not in {"direct", "move_base"}:
            raise ValueError("navigation_backend must be direct or move_base")
        self.command_topic = str(
            rospy.get_param("~command_topic", "/qrs_anymal/cmd_vel_m0")
        )
        self.pose_topic = str(rospy.get_param("~pose_topic", "/amcl_pose"))
        self.experiment_id = str(
            rospy.get_param("~experiment_id", "P01-E12-M0")
        )
        if start_mode not in {"start", "resume"}:
            raise ValueError("start_mode must be start or resume")
        self.route = load_route(route_path)
        if start_mode == "resume":
            self.progress = restore_progress(self.route, load_json(self.progress_path))
        else:
            if self.progress_path.exists() or self.event_log_path.exists() or self.summary_path.exists():
                raise FileExistsError("start mode refuses to overwrite existing E12 mission files")
            self.progress = new_progress(self.route)

        self.pose: Optional[Dict[str, float]] = None
        self.arrival_pose: Optional[Dict[str, float]] = None
        self.waypoint_started = time.monotonic()
        self.inspection_started: Optional[float] = None
        self.pause_started: Optional[float] = None
        self.summary_written = self.summary_path.exists()
        self.return_started: Optional[float] = None
        self.command_publisher = rospy.Publisher(
            self.command_topic, Twist, queue_size=1
        )
        self.move_base_client = None
        self.move_base_goal_key = None
        self.clear_costmaps = None
        if self.navigation_backend == "move_base":
            import actionlib
            from move_base_msgs.msg import MoveBaseAction

            self.move_base_client = actionlib.SimpleActionClient(
                "/move_base", MoveBaseAction
            )
            if not self.move_base_client.wait_for_server(rospy.Duration(60.0)):
                raise RuntimeError("move_base action server did not become ready")
            self.clear_costmaps = rospy.ServiceProxy(
                "/move_base/clear_costmaps", Empty
            )
        self.state_publisher = rospy.Publisher(
            "/p01/patrol/state", String, queue_size=1, latch=True
        )
        self.target_publisher = rospy.Publisher(
            "/p01/patrol/target", PoseStamped, queue_size=1, latch=True
        )
        self.pose_subscriber = rospy.Subscriber(
            self.pose_topic, PoseWithCovarianceStamped, self._pose_callback, queue_size=10
        )
        self.pause_service = rospy.Service(
            "/p01/patrol/pause", Trigger, self._pause
        )
        self.resume_service = rospy.Service(
            "/p01/patrol/resume", Trigger, self._resume
        )
        self.restart_service = rospy.Service(
            "/p01/patrol/restart_from_beginning", Trigger, self._restart
        )
        self._persist()
        self._append_event("process_started", start_mode)
        self._publish_state()
        rospy.on_shutdown(self.stop)

    def _pose_callback(self, message: Any) -> None:
        orientation = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        self.pose = {
            "x": float(message.pose.pose.position.x),
            "y": float(message.pose.pose.position.y),
            "yaw": yaw,
        }

    def _current_waypoint(self) -> Mapping[str, Any]:
        return self.route["waypoints"][int(self.progress["current_index"])]

    def _persist(self) -> None:
        write_json(self.progress_path, self.progress)

    def _append_event(self, event: str, reason: Optional[str] = None) -> None:
        self.event_log_path.parent.mkdir(parents=True, exist_ok=True)
        index = int(self.progress["current_index"])
        waypoint_id = (
            self.route["waypoints"][index]["id"]
            if index < len(self.route["waypoints"])
            else None
        )
        payload = {
            "timestamp": datetime.now(timezone.utc).isoformat(),
            "event": event,
            "state": self.progress["state"],
            "current_index": index,
            "waypoint_id": waypoint_id,
            "reason": reason,
        }
        with self.event_log_path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(payload, sort_keys=True) + "\n")

    def _publish_state(self) -> None:
        from std_msgs.msg import String

        index = int(self.progress["current_index"])
        waypoint_id = (
            self.route["waypoints"][index]["id"]
            if index < len(self.route["waypoints"])
            else None
        )
        message = String()
        message.data = json.dumps(
            {
                "route_id": self.route["route_id"],
                "state": self.progress["state"],
                "current_index": index,
                "waypoint_id": waypoint_id,
                "retry_count": self.progress["retry_count"],
                "completed_records": len(self.progress["records"]),
            },
            sort_keys=True,
        )
        self.state_publisher.publish(message)

    def _transition(self, state: str, reason: Optional[str] = None) -> None:
        previous = self.progress["state"]
        self.progress["previous_state"] = previous
        self.progress["state"] = state
        self._persist()
        self._append_event(previous + "->" + state, reason)
        self._publish_state()

    def _publish_target(self, waypoint: Mapping[str, Any]) -> None:
        import rospy
        from geometry_msgs.msg import PoseStamped

        message = PoseStamped()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = "map"
        message.pose.position.x = float(waypoint["x"])
        message.pose.position.y = float(waypoint["y"])
        message.pose.orientation.z = math.sin(float(waypoint["yaw"]) / 2.0)
        message.pose.orientation.w = math.cos(float(waypoint["yaw"]) / 2.0)
        self.target_publisher.publish(message)

    def _command(self, linear_x: float, angular_z: float) -> None:
        from geometry_msgs.msg import Twist

        message = Twist()
        message.linear.x = linear_x
        message.angular.z = angular_z
        self.command_publisher.publish(message)

    def _send_move_base_goal(self, waypoint: Mapping[str, Any], key: Any) -> None:
        import rospy
        from move_base_msgs.msg import MoveBaseGoal

        if self.move_base_client is None:
            raise RuntimeError("move_base client is unavailable")
        if self.move_base_goal_key == key:
            return
        goal = MoveBaseGoal()
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.pose.position.x = float(waypoint["x"])
        goal.target_pose.pose.position.y = float(waypoint["y"])
        goal.target_pose.pose.orientation.z = math.sin(float(waypoint["yaw"]) / 2.0)
        goal.target_pose.pose.orientation.w = math.cos(float(waypoint["yaw"]) / 2.0)
        self.move_base_client.send_goal(goal)
        self.move_base_goal_key = key

    def _move_base_outcome(self) -> Optional[str]:
        from actionlib_msgs.msg import GoalStatus

        if self.move_base_client is None or self.move_base_goal_key is None:
            return None
        state = self.move_base_client.get_state()
        if state == GoalStatus.SUCCEEDED:
            return "succeeded"
        if state in {
            GoalStatus.ABORTED,
            GoalStatus.REJECTED,
            GoalStatus.RECALLED,
            GoalStatus.LOST,
        }:
            return "failed"
        return None

    def stop(self) -> None:
        import rospy

        try:
            if self.move_base_client is not None and self.move_base_goal_key is not None:
                self.move_base_client.cancel_goal()
                self.move_base_goal_key = None
            self._command(0.0, 0.0)
        except rospy.ROSException:
            pass

    def _pause(self, _request: Any) -> Any:
        from std_srvs.srv import TriggerResponse

        if self.progress["state"] in {"PAUSED", "FINISHED", "SAFE_STOP"}:
            return TriggerResponse(success=False, message="mission cannot pause in current state")
        self.progress["pause_count"] = int(self.progress["pause_count"]) + 1
        self.pause_started = time.monotonic()
        self.stop()
        self._transition("PAUSED", "pause service")
        return TriggerResponse(success=True, message="mission paused and checkpoint persisted")

    def _resume(self, _request: Any) -> Any:
        from std_srvs.srv import TriggerResponse

        if self.progress["state"] != "PAUSED":
            return TriggerResponse(success=False, message="mission is not paused")
        target = str(self.progress.get("previous_state") or "NAVIGATE")
        if target in {"PAUSED", "INIT", "FINISHED", "SAFE_STOP"}:
            target = "NAVIGATE"
        if self.pause_started is not None:
            paused_for = time.monotonic() - self.pause_started
            self.waypoint_started += paused_for
            if self.inspection_started is not None:
                self.inspection_started += paused_for
        self.progress["resume_count"] = int(self.progress["resume_count"]) + 1
        self.pause_started = None
        self._transition(target, "resume service")
        return TriggerResponse(success=True, message="mission resumed without losing progress")

    def _restart(self, _request: Any) -> Any:
        from std_srvs.srv import TriggerResponse

        self.stop()
        pause_count = int(self.progress.get("pause_count", 0))
        resume_count = int(self.progress.get("resume_count", 0))
        self.progress = new_progress(self.route)
        self.progress["pause_count"] = pause_count
        self.progress["resume_count"] = resume_count
        self.waypoint_started = time.monotonic()
        self.inspection_started = None
        self.arrival_pose = None
        self._persist()
        self._append_event("restart_from_beginning", "restart service")
        self._publish_state()
        return TriggerResponse(success=True, message="mission restarted from checkpoint 0")

    def _record_success(self, waypoint: Mapping[str, Any]) -> None:
        if self.arrival_pose is None:
            raise RuntimeError("arrival pose is missing")
        elapsed = max(0.0, time.monotonic() - self.waypoint_started)
        position_error = math.hypot(
            self.arrival_pose["x"] - float(waypoint["x"]),
            self.arrival_pose["y"] - float(waypoint["y"]),
        )
        heading_error = abs(
            math.degrees(normalize_angle(self.arrival_pose["yaw"] - float(waypoint["yaw"])))
        )
        self.progress["records"].append(
            {
                "waypoint_id": waypoint["id"],
                "goal_pose": {"x": waypoint["x"], "y": waypoint["y"], "yaw": waypoint["yaw"]},
                "actual_arrival_pose": dict(self.arrival_pose),
                "arrival_error_m": position_error,
                "arrival_heading_error_deg": heading_error,
                "elapsed_seconds": elapsed,
                "retry_count": int(self.progress["retry_count"]),
                "inspection_result": "passed",
                "failure_reason": None,
                "required": bool(waypoint["required"]),
                "outcome": "succeeded",
            }
        )
        self._persist()

    def _record_skip(self, waypoint: Mapping[str, Any], reason: str) -> None:
        self.progress["records"].append(
            {
                "waypoint_id": waypoint["id"],
                "goal_pose": {"x": waypoint["x"], "y": waypoint["y"], "yaw": waypoint["yaw"]},
                "actual_arrival_pose": dict(self.pose) if self.pose is not None else None,
                "arrival_error_m": None,
                "arrival_heading_error_deg": None,
                "elapsed_seconds": max(0.0, time.monotonic() - self.waypoint_started),
                "retry_count": int(self.progress["retry_count"]),
                "inspection_result": "not_run",
                "failure_reason": reason,
                "required": bool(waypoint["required"]),
                "outcome": "skipped",
            }
        )
        self._persist()

    def _handle_failure(self, reason: str) -> None:
        import rospy

        waypoint = self._current_waypoint()
        retries = int(self.progress["retry_count"])
        if retries < int(waypoint["max_retries"]):
            self.progress["retry_count"] = retries + 1
            self.stop()
            if self.clear_costmaps is not None:
                try:
                    self.clear_costmaps()
                except rospy.ServiceException as exc:
                    rospy.logwarn("move_base costmap clear failed before retry: %s", exc)
            self._transition("RETRY", reason)
            return
        policy = waypoint["on_failure"]
        self.progress["failure_reason"] = reason
        self.stop()
        if policy == "skip" and not waypoint["required"]:
            self._record_skip(waypoint, reason)
            self._transition("SKIP", reason)
        elif policy == "return":
            self.return_started = time.monotonic()
            self._transition("RETURN", reason)
        else:
            self._transition("SAFE_STOP", reason)

    def _write_summary(self) -> None:
        if self.summary_written:
            return
        summary = build_mission_summary(self.route, self.progress)
        summary["experiment_id"] = self.experiment_id
        write_json(self.summary_path, summary)
        self.summary_written = True
        self._append_event("summary_written")

    def tick(self) -> None:
        state = self.progress["state"]
        if state == "INIT":
            self.waypoint_started = time.monotonic()
            self._transition("NAVIGATE", "mission initialized")
            return
        if state == "PAUSED":
            self.stop()
            return
        if state in {"FINISHED", "SAFE_STOP"}:
            self.stop()
            self._write_summary()
            return
        if state == "RETRY":
            self.waypoint_started = time.monotonic()
            self.arrival_pose = None
            self._transition("NAVIGATE", "retry started")
            return
        if state == "SKIP":
            self._transition("NEXT", "optional checkpoint skipped")
            return
        if state == "NEXT":
            self.progress["current_index"] = int(self.progress["current_index"]) + 1
            self.progress["retry_count"] = 0
            self.progress["failure_reason"] = None
            self.arrival_pose = None
            self.inspection_started = None
            self._persist()
            if int(self.progress["current_index"]) >= len(self.route["waypoints"]):
                self._transition("FINISHED", "all checkpoints processed")
            else:
                self.waypoint_started = time.monotonic()
                self._transition("NAVIGATE", "next checkpoint")
            return
        if state == "ARRIVED":
            self.inspection_started = time.monotonic()
            self._transition("INSPECT", "arrival accepted")
            return
        if state == "INSPECT":
            self.stop()
            waypoint = self._current_waypoint()
            if self.inspection_started is None:
                self.inspection_started = time.monotonic()
            if time.monotonic() - self.inspection_started >= float(waypoint["inspect_seconds"]):
                self._record_success(waypoint)
                self._transition("NEXT", "inspection passed")
            return
        if state == "RETURN":
            if self.pose is None:
                return
            return_id = self.route["return_waypoint_id"]
            waypoint = next(item for item in self.route["waypoints"] if item["id"] == return_id)
            self._publish_target(waypoint)
            if self.navigation_backend == "move_base":
                self._send_move_base_goal(waypoint, ("return", return_id))
                outcome = self._move_base_outcome()
                if outcome == "succeeded":
                    self.move_base_goal_key = None
                    self.stop()
                    self._transition("SAFE_STOP", "returned after checkpoint failure")
                elif outcome == "failed":
                    self.move_base_goal_key = None
                    self.stop()
                    self._transition("SAFE_STOP", "move_base return failed")
                elif self.return_started is not None and time.monotonic() - self.return_started > 120.0:
                    self.stop()
                    self._transition("SAFE_STOP", "return timeout")
                return
            guidance = compute_guidance(self.pose, waypoint, self.route["control"])
            self._command(guidance["linear_x"], guidance["angular_z"])
            if guidance["arrived"]:
                self.stop()
                self._transition("SAFE_STOP", "returned after checkpoint failure")
            elif self.return_started is not None and time.monotonic() - self.return_started > 45.0:
                self.stop()
                self._transition("SAFE_STOP", "return timeout")
            return
        if state != "NAVIGATE":
            raise RuntimeError("unhandled patrol state: " + str(state))
        if self.pose is None:
            return
        waypoint = self._current_waypoint()
        self._publish_target(waypoint)
        if time.monotonic() - self.waypoint_started > float(waypoint["timeout_seconds"]):
            self._handle_failure("navigation timeout")
            return
        if self.navigation_backend == "move_base":
            index = int(self.progress["current_index"])
            self._send_move_base_goal(waypoint, ("waypoint", index))
            guidance = compute_guidance(self.pose, waypoint, self.route["control"])
            if guidance["arrived"]:
                self.arrival_pose = dict(self.pose)
                self.stop()
                self._transition("ARRIVED", "route pose tolerance satisfied")
                return
            outcome = self._move_base_outcome()
            if outcome == "succeeded":
                self.arrival_pose = dict(self.pose)
                self.move_base_goal_key = None
                self.stop()
                self._transition("ARRIVED", "move_base goal succeeded")
            elif outcome == "failed":
                self.move_base_goal_key = None
                self.stop()
                self._handle_failure("move_base goal failed")
            return
        guidance = compute_guidance(self.pose, waypoint, self.route["control"])
        self._command(guidance["linear_x"], guidance["angular_z"])
        if guidance["arrived"]:
            self.arrival_pose = dict(self.pose)
            self.stop()
            self._transition("ARRIVED", "pose tolerance satisfied")


def main() -> int:
    import rospy

    rospy.init_node("qrs_e12_patrol")
    try:
        node = PatrolNode()
        rate = rospy.Rate(float(node.route["control"]["rate_hz"]))
        while not rospy.is_shutdown():
            node.tick()
            rate.sleep()
    except rospy.ROSInterruptException:
        return 0
    except Exception as exc:
        rospy.logfatal("E12 patrol node failed: %s", exc)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
