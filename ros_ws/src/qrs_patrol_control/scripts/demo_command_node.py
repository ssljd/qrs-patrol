#!/usr/bin/env python3
"""Repeat a conservative locomotion command sequence for visual inspection."""

from geometry_msgs.msg import Twist
import rospy


PHASES = (
    (2.0, 0.0, 0.0, 0.0, "stand"),
    (6.0, 0.12, 0.0, 0.0, "forward"),
    (2.0, 0.0, 0.0, 0.0, "stand"),
    (6.0, -0.12, 0.0, 0.0, "reverse"),
    (2.0, 0.0, 0.0, 0.0, "stand"),
    (6.0, 0.0, 0.10, 0.0, "left"),
    (6.0, 0.0, -0.10, 0.0, "right"),
    (2.0, 0.0, 0.0, 0.0, "stand"),
    (6.0, 0.0, 0.0, 0.25, "turn_left"),
    (6.0, 0.0, 0.0, -0.25, "turn_right"),
)


def main():
    rospy.init_node("locomotion_demo_command")
    publisher = rospy.Publisher("/p01/cmd_vel_nav", Twist, queue_size=1)
    rate = rospy.Rate(10.0)
    phase_index = 0
    phase_started = rospy.Time.now()
    rospy.loginfo("Locomotion visual command sequence started; Ctrl-C stops it safely")
    while not rospy.is_shutdown():
        duration, linear_x, linear_y, angular_z, label = PHASES[phase_index]
        if (rospy.Time.now() - phase_started).to_sec() >= duration:
            phase_index = (phase_index + 1) % len(PHASES)
            phase_started = rospy.Time.now()
            duration, linear_x, linear_y, angular_z, label = PHASES[phase_index]
            rospy.loginfo("Locomotion visual phase: %s", label)
        message = Twist()
        message.linear.x = linear_x
        message.linear.y = linear_y
        message.angular.z = angular_z
        publisher.publish(message)
        rate.sleep()


if __name__ == "__main__":
    main()
