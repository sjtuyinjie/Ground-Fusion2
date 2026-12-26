#!/usr/bin/env python3
"""Relay /rslidar_raw to /rslidar_points and disturb the scans of one time interval.

Usage: degrade.py <mode> <value> <start s> <end s>      (seconds after the first scan)
  noise  <sigma>  add Gaussian noise of sigma metres to x, y and z of every point
  keep   <share>  keep a random share of the points, the others become NaN
  sector <angle>  keep only the points within this angle (degrees) of the x axis of the LiDAR, like a narrow field of view
Ground-Fusion++ (Table VIII) injects "artificial noise" in two intervals; kind and size are not given there.
"""
import sys

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2


class Degrade:
    def __init__(self, mode, value, start, end):
        self.mode, self.value, self.start, self.end = mode, value, start, end
        self.first = None
        self.count = 0
        self.rng = np.random.RandomState(1)
        self.pub = rospy.Publisher("/rslidar_points", PointCloud2, queue_size=20)
        rospy.Subscriber("/rslidar_raw", PointCloud2, self.callback, queue_size=20, buff_size=2 ** 26)

    def callback(self, msg):
        stamp = msg.header.stamp.to_sec()
        if self.first is None:
            self.first = stamp
        if self.start <= stamp - self.first < self.end:
            data = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step).copy()
            offset = {f.name: f.offset for f in msg.fields}
            if self.mode == "sector":
                x, y = (data[:, offset[k]:offset[k] + 4].copy().view(np.float32)[:, 0] for k in "xy")
                angle = np.degrees(np.abs(np.arctan2(y, x)))
                drop = ~(np.nan_to_num(angle, nan=180.0) < self.value)
            else:
                drop = self.rng.rand(len(data)) >= self.value
            for name in "xyz":
                column = data[:, offset[name]:offset[name] + 4].copy().view(np.float32)[:, 0]
                if self.mode == "noise":
                    column = column + self.rng.normal(0, self.value, len(column)).astype(np.float32)
                else:
                    column[drop] = np.nan
                data[:, offset[name]:offset[name] + 4] = column.astype(np.float32).view(np.uint8).reshape(-1, 4)
            msg.data = data.tobytes()
            msg.is_dense = False
            self.count += 1
        self.pub.publish(msg)


def main():
    mode = sys.argv[1]
    if mode not in ("noise", "keep", "sector"):
        sys.exit("unknown mode " + mode)
    value, start, end = (float(v) for v in sys.argv[2:5])
    rospy.init_node("degrade_lidar")
    node = Degrade(mode, value, start, end)
    rospy.spin()
    print("[degrade] %s %g: %d scans changed" % (mode, value, node.count), flush=True)


if __name__ == "__main__":
    main()
