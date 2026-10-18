#!/usr/bin/env python3
"""Publish a deterministic local path used only for E10 RViz validation."""

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


def main():
    rospy.init_node("e10_reference_path")
    publisher = rospy.Publisher("/qrs_anymal/e10_reference_path", Path, queue_size=1, latch=True)
    rate = rospy.Rate(1.0)
    while not rospy.is_shutdown():
        stamp = rospy.Time.now()
        message = Path()
        message.header.stamp = stamp
        message.header.frame_id = "base_footprint"
        for x, y in ((0.0, 0.0), (0.5, 0.0), (1.0, 0.25), (1.5, 0.0)):
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        publisher.publish(message)
        rate.sleep()


if __name__ == "__main__":
    main()
