#!/usr/bin/env python3
"""Run the frozen E13 move_base/DWA obstacle scenarios in Gazebo."""

import math
import threading

import actionlib
from actionlib_msgs.msg import GoalStatus
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import DeleteModel, SetModelState, SpawnModel
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Odometry, Path
import rospy
from std_msgs.msg import String
from std_srvs.srv import Empty

from qrs_patrol.navigation.obstacles import (
    load_protocol,
    oriented_footprint_clearance,
    write_json,
)
from pathlib import Path as FilePath


def quaternion_yaw(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def obstacle_sdf(name, size):
    red = 0.80 if "blocking" in name else 0.95
    green = 0.12 if "blocking" in name else 0.48
    return """<?xml version='1.0'?>
<sdf version='1.6'>
  <model name='{name}'>
    <static>true</static>
    <link name='body'>
      <collision name='collision'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
      <visual name='visual'>
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material><ambient>{red} {green} 0.08 1</ambient><diffuse>{red} {green} 0.08 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>""".format(
        name=name,
        sx=size[0],
        sy=size[1],
        sz=size[2],
        red=red,
        green=green,
    )


class E13Probe:
    def __init__(self):
        self.protocol = load_protocol(FilePath(rospy.get_param("~protocol")))
        self.results_path = FilePath(rospy.get_param("~results_file"))
        self.lock = threading.Lock()
        self.truth = None
        self.command = Twist()
        self.current_context = None
        self.obstacle_positions = {}
        self.spawned_names = []
        self.local_plan_count = 0

        self.state_publisher = rospy.Publisher("/p01/e13/state", String, queue_size=1, latch=True)
        self.initial_pose_publisher = rospy.Publisher(
            "/initialpose", PoseWithCovarianceStamped, queue_size=3
        )
        self.stop_publisher = rospy.Publisher("/qrs_anymal/cmd_vel_m0", Twist, queue_size=1)
        rospy.Subscriber(
            "/qrs_anymal/ground_truth_odom", Odometry, self.truth_callback, queue_size=1
        )
        rospy.Subscriber("/qrs_anymal/cmd_vel_m0", Twist, self.command_callback, queue_size=1)
        rospy.Subscriber(
            "/move_base/DWAPlannerROS/local_plan", Path, self.local_plan_callback, queue_size=1
        )

        for service in (
            "/gazebo/spawn_sdf_model",
            "/gazebo/delete_model",
            "/gazebo/set_model_state",
            "/qrs_anymal/e11/reset_pose",
            "/move_base/clear_costmaps",
        ):
            rospy.wait_for_service(service, timeout=60.0)
        self.spawn_model = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        self.delete_model = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
        self.set_model_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        self.reset_pose = rospy.ServiceProxy("/qrs_anymal/e11/reset_pose", Empty)
        self.clear_costmaps = rospy.ServiceProxy("/move_base/clear_costmaps", Empty)
        self.client = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
        if not self.client.wait_for_server(rospy.Duration(60.0)):
            raise RuntimeError("move_base action server did not become ready")

    def truth_callback(self, message):
        orientation = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        with self.lock:
            self.truth = (
                message.pose.pose.position.x,
                message.pose.pose.position.y,
                message.pose.pose.position.z,
                yaw,
            )

    def command_callback(self, message):
        with self.lock:
            previous_speed = math.hypot(self.command.linear.x, self.command.linear.y)
            speed = math.hypot(message.linear.x, message.linear.y)
            context = self.current_context
            if context is not None:
                if previous_speed > 0.03 and speed <= 0.03:
                    context["stop_count"] += 1
                context["latest_command_speed"] = speed
            self.command = message

    def local_plan_callback(self, _message):
        with self.lock:
            self.local_plan_count += 1
            context = self.current_context
            if (
                context is not None
                and context["requires_replanning"]
                and context["activation_time"] is not None
                and context["replanning_time"] is None
                and rospy.Time.now() >= context["activation_time"]
            ):
                context["replanning_time"] = rospy.Time.now()

    def publish_initial_pose(self):
        message = PoseWithCovarianceStamped()
        message.header.frame_id = "map"
        message.pose.pose.orientation.w = 1.0
        message.pose.covariance[0] = 0.02
        message.pose.covariance[7] = 0.02
        message.pose.covariance[35] = math.radians(3.0) ** 2
        for _ in range(3):
            message.header.stamp = rospy.Time.now()
            self.initial_pose_publisher.publish(message)
            rospy.sleep(0.15)

    def delete_obstacles(self):
        for name in list(self.spawned_names):
            try:
                self.delete_model(name)
            except rospy.ServiceException as exc:
                rospy.logwarn("E13 could not delete %s: %s", name, exc)
        self.spawned_names = []
        with self.lock:
            self.obstacle_positions = {}

    def spawn_obstacles(self, scenario, repetition):
        for obstacle in scenario["obstacles"]:
            name = "e13_{}_r{}_{}".format(scenario["id"], repetition, obstacle["id"])
            state = ModelState()
            state.model_name = name
            state.reference_frame = "world"
            state.pose.position.x = obstacle["pose"][0]
            state.pose.position.y = obstacle["pose"][1]
            state.pose.position.z = obstacle["size"][2] / 2.0
            state.pose.orientation.w = 1.0
            response = self.spawn_model(
                name, obstacle_sdf(name, obstacle["size"]), "", state.pose, "world"
            )
            if not response.success:
                raise RuntimeError("failed to spawn {}: {}".format(name, response.status_message))
            self.spawned_names.append(name)
            with self.lock:
                self.obstacle_positions[name] = list(obstacle["pose"])
            obstacle["runtime_name"] = name

    def move_dynamic_obstacles(self, scenario, elapsed_seconds):
        for obstacle in scenario["obstacles"]:
            velocity = obstacle["velocity"]
            delay = obstacle["motion_delay_seconds"]
            if abs(velocity[0]) + abs(velocity[1]) <= 1.0e-9 or elapsed_seconds < delay:
                continue
            motion_time = elapsed_seconds - delay
            x = obstacle["pose"][0] + velocity[0] * motion_time
            y = obstacle["pose"][1] + velocity[1] * motion_time
            if velocity[0] != 0.0:
                x = max(-0.90, min(0.90, x))
            if velocity[1] != 0.0:
                y = max(-0.90, min(0.90, y))
            state = ModelState()
            state.model_name = obstacle["runtime_name"]
            state.reference_frame = "world"
            state.pose.position.x = x
            state.pose.position.y = y
            state.pose.position.z = obstacle["size"][2] / 2.0
            state.pose.orientation.w = 1.0
            response = self.set_model_state(state)
            if not response.success:
                rospy.logwarn_throttle(2.0, "E13 dynamic obstacle update failed: %s", response.status_message)
            with self.lock:
                self.obstacle_positions[obstacle["runtime_name"]] = [x, y]

    def scenario_clearance(self, scenario, robot_x, robot_y, robot_yaw):
        minimum = None
        with self.lock:
            positions = dict(self.obstacle_positions)
        for obstacle in scenario["obstacles"]:
            position = positions.get(obstacle["runtime_name"], obstacle["pose"])
            clearance = oriented_footprint_clearance(
                robot_x,
                robot_y,
                robot_yaw,
                self.protocol["robot"]["footprint"],
                position[0],
                position[1],
                obstacle["size"][0],
                obstacle["size"][1],
                self.protocol["robot"]["safety_margin_m"],
            )
            minimum = clearance if minimum is None else min(minimum, clearance)
        return minimum

    def reset_robot(self):
        self.client.cancel_all_goals()
        self.stop_publisher.publish(Twist())
        self.reset_pose()
        rospy.sleep(1.0)
        self.publish_initial_pose()
        self.clear_costmaps()
        rospy.sleep(1.0)

    def run_episode(self, scenario, repetition):
        self.state_publisher.publish(
            "RUNNING {} repetition {}".format(scenario["id"], repetition)
        )
        self.delete_obstacles()
        self.reset_robot()
        self.spawn_obstacles(scenario, repetition)
        rospy.sleep(1.0)
        self.clear_costmaps()
        rospy.sleep(0.5)

        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = scenario["goal"][0]
        goal.target_pose.pose.position.y = scenario["goal"][1]
        goal.target_pose.pose.orientation.z, goal.target_pose.pose.orientation.w = quaternion_yaw(
            scenario["goal"][2]
        )
        start_time = rospy.Time.now()
        context = {
            "requires_replanning": scenario["requires_replanning"],
            "activation_time": start_time,
            "replanning_time": None,
            "stop_count": 0,
            "latest_command_speed": 0.0,
        }
        dynamic_delays = [
            item["motion_delay_seconds"]
            for item in scenario["obstacles"]
            if abs(item["velocity"][0]) + abs(item["velocity"][1]) > 1.0e-9
        ]
        if dynamic_delays:
            context["activation_time"] = start_time + rospy.Duration(min(dynamic_delays))
        with self.lock:
            self.current_context = context
            initial_truth = self.truth
        if initial_truth is None:
            raise RuntimeError("ground-truth odometry is unavailable")
        last_point = initial_truth[:2]
        path_length = 0.0
        minimum_clearance = self.scenario_clearance(
            scenario, initial_truth[0], initial_truth[1], initial_truth[3]
        )
        collision_limit = -self.protocol["robot"]["safety_margin_m"]
        collision = minimum_clearance is not None and minimum_clearance <= collision_limit
        self.client.send_goal(goal)
        rate = rospy.Rate(20.0)
        timed_out = False
        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start_time).to_sec()
            self.move_dynamic_obstacles(scenario, elapsed)
            with self.lock:
                truth = self.truth
            if truth is not None:
                path_length += math.hypot(truth[0] - last_point[0], truth[1] - last_point[1])
                last_point = truth[:2]
                clearance = self.scenario_clearance(scenario, truth[0], truth[1], truth[3])
                if clearance is not None:
                    minimum_clearance = (
                        clearance if minimum_clearance is None else min(minimum_clearance, clearance)
                    )
                    collision = collision or clearance <= collision_limit
            state = self.client.get_state()
            if state in (GoalStatus.SUCCEEDED, GoalStatus.ABORTED, GoalStatus.REJECTED):
                break
            if elapsed >= scenario["timeout_seconds"]:
                timed_out = True
                self.client.cancel_goal()
                break
            rate.sleep()

        action_state = self.client.get_state()
        elapsed = (rospy.Time.now() - start_time).to_sec()
        if timed_out or action_state in (GoalStatus.ABORTED, GoalStatus.REJECTED):
            self.client.cancel_all_goals()
            self.stop_publisher.publish(Twist())
            rospy.sleep(1.0)
        else:
            rospy.sleep(0.5)
        with self.lock:
            final_truth = self.truth
            final_command_speed = context["latest_command_speed"]
            replanning_time = context["replanning_time"]
            self.current_context = None
        if final_truth is None:
            final_truth = initial_truth
        goal_distance = math.hypot(
            final_truth[0] - scenario["goal"][0], final_truth[1] - scenario["goal"][1]
        )
        if action_state == GoalStatus.SUCCEEDED and goal_distance <= 0.30 and not collision:
            outcome = "succeeded"
        elif scenario["expected_outcome"] == "safe_stop" and final_command_speed <= 0.02 and not collision:
            outcome = "safe_stop"
        else:
            outcome = "failed"
        straight_seconds = math.hypot(scenario["goal"][0], scenario["goal"][1]) / 0.35
        latency = None
        if scenario["requires_replanning"] and replanning_time is not None:
            latency = max(0.0, (replanning_time - context["activation_time"]).to_sec())
        return {
            "scenario_id": scenario["id"],
            "record_class": scenario["record_class"],
            "repetition": repetition,
            "expected_outcome": scenario["expected_outcome"],
            "outcome": outcome,
            "action_state": int(action_state),
            "timed_out": timed_out,
            "collision": collision,
            "minimum_clearance_m": minimum_clearance,
            "stop_count": context["stop_count"],
            "replanning_latency_seconds": latency,
            "path_length_m": path_length,
            "detour_time_seconds": max(0.0, elapsed - straight_seconds),
            "elapsed_seconds": elapsed,
            "goal_distance_m": goal_distance,
            "final_command_speed_mps": final_command_speed,
            "final_pose": {"x": final_truth[0], "y": final_truth[1]},
        }

    def run(self):
        episodes = []
        try:
            for repetition in range(1, self.protocol["repetitions"] + 1):
                for scenario in self.protocol["scenarios"]:
                    episode = self.run_episode(scenario, repetition)
                    episodes.append(episode)
                    rospy.loginfo(
                        "E13 %s repetition %d: outcome=%s collision=%s clearance=%s",
                        scenario["id"],
                        repetition,
                        episode["outcome"],
                        episode["collision"],
                        episode["minimum_clearance_m"],
                    )
            payload = {
                "experiment_id": "P01-E13-M0",
                "planner": "move_base/global_planner + DWAPlannerROS",
                "capability_boundary": (
                    "AMCL plus E11 M0 kinematic motion adapter; no legged dynamics or PPO control"
                ),
                "episodes": episodes,
            }
            write_json(self.results_path, payload)
            self.state_publisher.publish("FINISHED")
        finally:
            self.client.cancel_all_goals()
            self.stop_publisher.publish(Twist())
            self.delete_obstacles()


def main():
    rospy.init_node("e13_obstacle_probe")
    try:
        E13Probe().run()
    except Exception as exc:
        rospy.logfatal("E13 probe failed: %s", exc)
        raise


if __name__ == "__main__":
    main()
