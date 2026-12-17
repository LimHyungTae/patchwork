#!/usr/bin/env python3
"""Publish PCD scans to the Patchwork node one by one and log its ground / non-ground output.

Usage: scan_player.py <ascii_pcd> [<ascii_pcd> ...]
Each file must be an ASCII PCD (run_demo.sh converts the bundled binary_compressed files with
pcl_convert_pcd_ascii_binary). Non-finite points are dropped. Exit code 0 if every scan got a
non-empty ground and non-ground result, 1 otherwise.
"""
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

INPUT_TOPIC = "/demo/points"
GROUND_TOPIC = "/patchwork/ground"
NONGROUND_TOPIC = "/patchwork/non_ground"
TIMEOUT_S = 60.0


def read_ascii_pcd(path):
    fields = []
    with open(path, "r", encoding="ascii") as f:
        for line in f:
            tok = line.split()
            if not tok:
                continue
            if tok[0] == "FIELDS":
                fields = tok[1:]
            if tok[0] == "DATA":
                if tok[1] != "ascii":
                    raise ValueError(f"{path}: DATA {tok[1]} (need ascii)")
                break
        data = np.loadtxt(f, dtype=np.float64, ndmin=2)
    xyz = data[:, [fields.index("x"), fields.index("y"), fields.index("z")]].astype(
        np.float32
    )
    return xyz[np.all(np.isfinite(xyz), axis=1)], data.shape[0]


def to_msg(xyz, stamp, frame_id):
    # PointXYZL layout as the node converts with pcl::fromROSMsg<pcl::PointXYZL>
    cloud = np.zeros(
        xyz.shape[0], dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("label", "<u4")]
    )
    cloud["x"], cloud["y"], cloud["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = xyz.shape[0]
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="label", offset=12, datatype=PointField.UINT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = 16 * xyz.shape[0]
    msg.is_dense = True
    msg.data = cloud.tobytes()
    return msg


class Player(Node):
    def __init__(self):
        super().__init__("scan_player")
        qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.pub = self.create_publisher(PointCloud2, INPUT_TOPIC, qos)
        self.result = {}
        self.create_subscription(
            PointCloud2, GROUND_TOPIC, lambda m: self.on_out("ground", m), qos
        )
        self.create_subscription(
            PointCloud2, NONGROUND_TOPIC, lambda m: self.on_out("nonground", m), qos
        )

    def on_out(self, kind, msg):
        self.result[(msg.header.frame_id, kind)] = msg.width * msg.height

    def spin_until(self, cond, timeout):
        t0 = time.monotonic()
        while rclpy.ok() and not cond() and time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        return cond()


def main():
    files = sys.argv[1:]
    rclpy.init()
    node = Player()
    log = node.get_logger()
    if not node.spin_until(
        lambda: node.pub.get_subscription_count() > 0
        and node.count_publishers(GROUND_TOPIC) > 0,
        TIMEOUT_S,
    ):
        log.error("[demo] Patchwork node not found")
        print("[demo] RESULT: FAIL", flush=True)
        return 1
    ok = 0
    for path in files:
        name = path.rsplit("/", 1)[-1].replace(".pcd", "")
        xyz, n_raw = read_ascii_pcd(path)
        node.pub.publish(to_msg(xyz, node.get_clock().now().to_msg(), name))
        got = node.spin_until(
            lambda: (name, "ground") in node.result
            and (name, "nonground") in node.result,
            TIMEOUT_S,
        )
        if not got:
            print(f"[demo] {name}: no output within {TIMEOUT_S:.0f} s", flush=True)
            continue
        g, ng = node.result[(name, "ground")], node.result[(name, "nonground")]
        pct = 100.0 * g / max(1, g + ng)
        print(
            f"[demo] {name}: {n_raw} points ({xyz.shape[0]} finite) -> ground={g} "
            f"nonground={ng} ({pct:.1f}% ground)",
            flush=True,
        )
        if g > 0 and ng > 0 and not math.isnan(pct):
            ok += 1
    print(f"[demo] bundled scans: {ok}/{len(files)} segmented", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok == len(files) and files else 1


if __name__ == "__main__":
    sys.exit(main())
