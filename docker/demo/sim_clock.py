#!/usr/bin/env python3
"""Publish /clock at a chosen real-time factor (argument), in steps of 2 ms of simulated time."""
import sys
import time

import rospy
from rosgraph_msgs.msg import Clock

STEP = 0.002


def main():
    rtf = float(sys.argv[1])
    rospy.init_node("sim_clock", disable_rostime=True)
    pub = rospy.Publisher("/clock", Clock, queue_size=10)
    start = time.monotonic()
    count = 0
    while not rospy.is_shutdown():
        count += 1
        pub.publish(Clock(rospy.Time.from_sec(100.0 + count * STEP)))
        delay = start + count * STEP / rtf - time.monotonic()
        if delay > 0:
            time.sleep(delay)


if __name__ == "__main__":
    main()
