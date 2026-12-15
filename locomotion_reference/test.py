"""
Basic matplotlib plot: actual (ground-truth) path of our controller vs the baseline on the terrain-course loop.

Usage: python3 plot_vs_baseline.py <output.png> <controller bag> <baseline bag>
"""
import sys

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from typing_extensions import deprecated

matplotlib.use("Agg")


@deprecated( "Not wired in (code audit 2026-12-14): stray plotting script, not installed and run by nothing. See CODE_REVIEW.md" )
def last_paths(bag):
    """
    Read the last planned path and the last ground-truth followed path from a bag.

    Parameters
    ----------
    bag : str
        Path of the MCAP bag.

    Returns
    -------
    dict of str to ndarray, shape (n, 2)
        For each of /path and /trajectory/followed_ground_truth present in the bag, the x, y positions of its last
        message's poses, m.
    """
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/path", "/trajectory/followed_ground_truth"]))
    paths = {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, get_message(types[topic]))
        paths[topic] = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
    return paths


output, controller_bag, baseline_bag = sys.argv[1:4]
controller, baseline = last_paths(controller_bag), last_paths(baseline_bag)
waypoints = np.vstack([[0.0, 0.0], controller["/path"]])

plt.figure(figsize=(7, 7))
plt.plot(waypoints[:, 0], waypoints[:, 1], "ko--", markersize=5, linewidth=1, label="waypoints")
plt.plot(*baseline["/trajectory/followed_ground_truth"].T, linewidth=2, label="baseline (Legubiao, its own estimator)")
plt.plot(*controller["/trajectory/followed_ground_truth"].T, linewidth=2, label="our controller (ground-truth odometry)")
plt.axis("equal")
plt.xlabel("x (m)")
plt.ylabel("y (m)")
plt.title("Terrain-course loop: actual (ground-truth) path")
plt.legend()
plt.grid(True)
plt.savefig(output, dpi=150, bbox_inches="tight")
print(output)
