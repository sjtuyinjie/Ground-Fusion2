#!/usr/bin/env python3
"""Publish grey images on /camera/color/image_raw/compressed at a fixed rate, stamped with the time of the IMU messages.

The LIO node ends its LiDAR slices at image times, so it gives no output without images. This allows the LIO part to be run
on a bag that has only LiDAR and IMU. Usage: blank_camera.py <rate Hz> <imu topic>
"""
import sys

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import CompressedImage, Imu


def main():
    period = 1.0 / float(sys.argv[1])
    rospy.init_node("blank_camera")
    pub = rospy.Publisher("/camera/color/image_raw/compressed", CompressedImage, queue_size=50)
    jpeg = cv2.imencode(".jpg", np.full((480, 640, 3), 128, np.uint8))[1].tobytes()
    state = {"next": None, "count": 0}

    def callback(msg):
        stamp = msg.header.stamp.to_sec()
        if state["next"] is None:
            state["next"] = stamp
        if stamp >= state["next"]:
            image = CompressedImage(format="jpeg", data=jpeg)
            image.header.stamp = msg.header.stamp
            pub.publish(image)
            state["next"] += period
            state["count"] += 1

    rospy.Subscriber(sys.argv[2], Imu, callback, queue_size=2000)
    rospy.spin()
    print("[blank_camera] %d images" % state["count"], flush=True)


if __name__ == "__main__":
    main()
