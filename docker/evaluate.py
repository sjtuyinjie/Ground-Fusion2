#!/usr/bin/env python3
"""ATE RMSE of the fused, LIO and VIO trajectories of one run (rotation and translation aligned, no scale).

Usage: evaluate.py <gt txt> <recorded bag> <case> <run> <output prefix>
Topics: /laser_pose (Ground-Fusion++ output), /orin_laser_pose (LIO alone), vio.txt (VIO alone).
The estimate is interpolated at the ground-truth stamps; evo (nearest stamp) is printed for comparison.
"""
import json
import sys
from pathlib import Path

import numpy as np
import rosbag
from evo.core import geometry, metrics, sync
from evo.core.trajectory import PoseTrajectory3D


def align(src, dst):
    """Rotation and translation that map src on dst (Kabsch)."""
    ms, md = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((dst - md).T @ (src - ms))
    rot = u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt
    return rot, md - rot @ ms


def own_ate(gt, est):
    """RMSE, largest error and number of ground-truth poses inside the span of the estimate."""
    ref = gt[(gt[:, 0] >= est[0, 0]) & (gt[:, 0] <= est[-1, 0])]
    pos = np.column_stack([np.interp(ref[:, 0], est[:, 0], est[:, k]) for k in (1, 2, 3)])
    rot, trans = align(pos, ref[:, 1:4])
    err = np.linalg.norm(pos @ rot.T + trans - ref[:, 1:4], axis=1)
    return float(np.sqrt((err ** 2).mean())), float(err.max()), len(ref)


def evo_ate(gt, est):
    """The same number from evo (evo_ape tum -a --t_max_diff 0.05)."""
    def traj(a):
        return PoseTrajectory3D(a[:, 1:4], np.tile([1.0, 0, 0, 0], (len(a), 1)), a[:, 0])
    ref, cur = sync.associate_trajectories(traj(gt), traj(est), max_diff=0.05)
    try:
        cur.align(ref)
    except geometry.GeometryException:
        return float("nan")
    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((ref, cur))
    return float(ape.get_statistic(metrics.StatisticsType.rmse))


def clean(rows):
    """Sort out stamps that do not increase and rows that are not finite."""
    a = np.array(rows, dtype=float).reshape(-1, 4) if len(rows) else np.zeros((0, 4))
    bad = int((~np.isfinite(a)).any(1).sum())
    a = a[np.isfinite(a).all(1)]
    keep, last = [], -1.0
    for i, t in enumerate(a[:, 0]):
        if t > last:
            keep.append(i)
            last = t
    return a[keep], bad


def main():
    gt_file, bag_file, case, run, prefix = sys.argv[1:6]
    gt = np.loadtxt(gt_file)[:, :4]
    poses = {"/laser_pose": [], "/orin_laser_pose": []}
    texts = []
    with rosbag.Bag(bag_file) as bag:
        for topic, msg, _ in bag.read_messages(topics=list(poses) + ["/text"]):
            if topic == "/text":
                if msg.data != "" and (not texts or texts[-1][1] != msg.data):
                    texts.append((len(poses["/orin_laser_pose"]), msg.data))
                continue
            p = msg.pose.position
            poses[topic].append((msg.header.stamp.to_sec(), p.x, p.y, p.z))
    vio_file = Path(bag_file).parent / "vio.txt"
    vio = np.loadtxt(str(vio_file), ndmin=2) if vio_file.exists() and vio_file.stat().st_size else np.zeros((0, 8))
    out = {"case": case, "run": int(run), "switches": []}
    lio, _ = clean(poses["/orin_laser_pose"])
    for index, text in texts:
        stamp = lio[min(index, len(lio) - 1), 0] - gt[0, 0] if len(lio) else float("nan")
        out["switches"].append([round(float(stamp), 2), text])
    for name, rows in (("fused", poses["/laser_pose"]), ("lio", poses["/orin_laser_pose"]), ("vio", vio[:, :4])):
        est, bad = clean(rows)
        np.savetxt("%s_%s.txt" % (prefix, name), est, fmt="%.6f")
        if len(est) < 3:
            out[name] = {"ate": None, "poses": len(est), "coverage": 0.0}
            continue
        rmse, worst, used = own_ate(gt, est)
        out[name] = {"ate": round(rmse, 4), "evo": round(evo_ate(gt, est), 4), "max": round(worst, 3),
                     "coverage": round(used / len(gt), 4), "poses": len(est), "not_finite": bad,
                     "max_gap": round(float(np.diff(est[:, 0]).max()), 3)}
    print("[eval] " + json.dumps(out), flush=True)


if __name__ == "__main__":
    main()
