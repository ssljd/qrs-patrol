#!/usr/bin/env python3
"""Kinematic M0 motion plus bounded noisy simulator-truth odometry.

This deliberately bypasses legged locomotion. It exists only to validate the
ROS navigation chain before E15 connects the exported PPO policy.
"""

import math
import random
import threading

import rospy
from gazebo_msgs.msg import ModelState, ModelStates
from gazebo_msgs.srv import SetModelState
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import Empty, EmptyResponse
import tf2_ros


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


def set_yaw(quaternion, yaw):
    quaternion.x = 0.0
    quaternion.y = 0.0
    quaternion.z = math.sin(yaw / 2.0)
    quaternion.w = math.cos(yaw / 2.0)


class MotionAdapter:
    def __init__(self):
        self.model_name = rospy.get_param("~model_name", "qrs_anymal")
        self.update_rate = float(rospy.get_param("~update_rate", 50.0))
        self.command_timeout = float(rospy.get_param("~command_timeout", 0.5))
        self.position_noise_stddev = float(rospy.get_param("~position_noise_stddev", 0.02))
        self.heading_noise_stddev = math.radians(float(rospy.get_param("~heading_noise_stddev_deg", 1.0)))
        self.noise_correlation_seconds = float(rospy.get_param("~noise_correlation_seconds", 2.0))
        self.random = random.Random(int(rospy.get_param("~noise_seed", 110)))
        self.lock = threading.Lock()
        self.command = Twist()
        self.command_stamp = rospy.Time(0)
        self.target = None
        self.latest_observed_z = 0.5435
        self.motion_started = False
        self.noise = [0.0, 0.0, 0.0]
        self.last_update = None

        self.truth_publisher = rospy.Publisher(
            "/qrs_anymal/ground_truth_odom", Odometry, queue_size=10
        )
        self.odom_publisher = rospy.Publisher(
            "/qrs_anymal/odom", Odometry, queue_size=10
        )
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        self.model_subscriber = rospy.Subscriber(
            "/gazebo/model_states", ModelStates, self.model_callback, queue_size=1
        )
        self.command_subscriber = rospy.Subscriber(
            "/qrs_anymal/cmd_vel_m0", Twist, self.command_callback, queue_size=1
        )
        rospy.wait_for_service("/gazebo/set_model_state", timeout=30.0)
        self.set_model_state = rospy.ServiceProxy(
            "/gazebo/set_model_state", SetModelState, persistent=True
        )
        self.reset_service = rospy.Service(
            "/qrs_anymal/e11/reset_pose", Empty, self.reset_callback
        )
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.update_rate), self.timer_callback)

    def model_callback(self, message):
        try:
            index = message.name.index(self.model_name)
        except ValueError:
            return
        pose = message.pose[index]
        with self.lock:
            self.latest_observed_z = pose.position.z
            if self.target is None or not self.motion_started:
                self.target = [
                    pose.position.x,
                    pose.position.y,
                    pose.position.z,
                    yaw_from_quaternion(pose.orientation),
                ]

    def command_callback(self, message):
        with self.lock:
            self.command = message
            self.command_stamp = rospy.Time.now()
            if abs(message.linear.x) + abs(message.linear.y) + abs(message.angular.z) > 1.0e-6:
                self.motion_started = True

    def reset_callback(self, _request):
        with self.lock:
            self.target = [0.0, 0.0, self.latest_observed_z, 0.0]
            self.motion_started = True
            self.command = Twist()
            self.command_stamp = rospy.Time.now()
            self.noise = [0.0, 0.0, 0.0]
        self.apply_target()
        return EmptyResponse()

    def update_noise(self, dt):
        alpha = math.exp(-dt / self.noise_correlation_seconds)
        innovation_scale = math.sqrt(max(0.0, 1.0 - alpha * alpha))
        standard_deviations = (
            self.position_noise_stddev,
            self.position_noise_stddev,
            self.heading_noise_stddev,
        )
        for index, standard_deviation in enumerate(standard_deviations):
            self.noise[index] = (
                alpha * self.noise[index]
                + innovation_scale * self.random.gauss(0.0, standard_deviation)
            )

    def apply_target(self):
        if self.target is None:
            return
        state = ModelState()
        state.model_name = self.model_name
        state.reference_frame = "world"
        state.pose.position.x = self.target[0]
        state.pose.position.y = self.target[1]
        state.pose.position.z = self.target[2]
        set_yaw(state.pose.orientation, self.target[3])
        try:
            response = self.set_model_state(state)
            if not response.success:
                rospy.logwarn_throttle(2.0, "E11 set_model_state failed: %s", response.status_message)
        except rospy.ServiceException as exc:
            rospy.logwarn_throttle(2.0, "E11 set_model_state service error: %s", exc)

    def publish_odometry(self, stamp, command):
        if self.target is None:
            return
        truth = Odometry()
        truth.header.stamp = stamp
        truth.header.frame_id = "world"
        truth.child_frame_id = "base_footprint_truth"
        truth.pose.pose.position.x = self.target[0]
        truth.pose.pose.position.y = self.target[1]
        truth.pose.pose.position.z = self.target[2]
        set_yaw(truth.pose.pose.orientation, self.target[3])
        truth.twist.twist = command
        self.truth_publisher.publish(truth)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"
        odom.pose.pose.position.x = self.target[0] + self.noise[0]
        odom.pose.pose.position.y = self.target[1] + self.noise[1]
        odom.pose.pose.position.z = 0.0
        set_yaw(odom.pose.pose.orientation, self.target[3] + self.noise[2])
        odom.twist.twist = command
        odom.pose.covariance[0] = self.position_noise_stddev ** 2
        odom.pose.covariance[7] = self.position_noise_stddev ** 2
        odom.pose.covariance[35] = self.heading_noise_stddev ** 2
        self.odom_publisher.publish(odom)

        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = odom.child_frame_id
        transform.transform.translation.x = odom.pose.pose.position.x
        transform.transform.translation.y = odom.pose.pose.position.y
        transform.transform.rotation = odom.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

    def timer_callback(self, event):
        stamp = rospy.Time.now()
        with self.lock:
            if self.target is None:
                return
            if self.last_update is None:
                self.last_update = stamp
                return
            dt = min(0.1, max(0.0, (stamp - self.last_update).to_sec()))
            self.last_update = stamp
            command = self.command
            if (stamp - self.command_stamp).to_sec() > self.command_timeout:
                command = Twist()
            if self.motion_started:
                yaw = self.target[3]
                self.target[0] += (
                    math.cos(yaw) * command.linear.x - math.sin(yaw) * command.linear.y
                ) * dt
                self.target[1] += (
                    math.sin(yaw) * command.linear.x + math.cos(yaw) * command.linear.y
                ) * dt
                self.target[3] += command.angular.z * dt
                self.update_noise(dt)
                self.apply_target()
            self.publish_odometry(stamp, command)


def main():
    rospy.init_node("e11_m0_motion_adapter")
    MotionAdapter()
    rospy.logwarn(
        "E11 M0 motion adapter uses noisy simulator truth and bypasses legged locomotion; "
        "it must not be reported as M1 state estimation or PPO control."
    )
    rospy.spin()


if __name__ == "__main__":
    main()
