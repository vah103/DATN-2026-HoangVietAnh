#!/usr/bin/env python3
"""GĐ2 ROS2 map adapter: preserve SLAM/Nav2 /map (5cm), publish /mapex/map (10cm).

Conservative 2x2 block mapping: occupied/uncertain > 25 wins over unknown;
unknown wins over free; free only if ALL source cells observed free (0..25).
Never invent free geometry. Separate process, simulated domain only.
"""
import math
import os
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid

def guard():
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or int(os.environ.get("ROS_DOMAIN_ID", "0")) < 90:
        raise SystemExit("REFUSED: GĐ2 map adapter requires isolated simulation domain")

from gd2_map_10cm_core import downsample

class Adapter(Node):
    def __init__(self):
        super().__init__("gd2_mapex_10cm_adapter")
        self.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, "/mapex/map", qos)
        self.source_topic = os.environ.get("GD2_MAP_INPUT", "/map")
        self.sub = self.create_subscription(OccupancyGrid, self.source_topic, self.callback, qos)
        self.get_logger().info(f"MapEx occupancy source: {self.source_topic}")
        self.last_signature = None

    def callback(self, msg):
        try:
            res=float(msg.info.resolution)
            out=downsample(msg.data,msg.info.width,msg.info.height,res)
        except (ValueError,TypeError) as exc:
            self.get_logger().error(f"invalid SLAM map: {exc}")
            return
        dst=OccupancyGrid()
        dst.header=msg.header
        dst.info=msg.info
        dst.info.width=out.shape[1]
        dst.info.height=out.shape[0]
        dst.info.resolution=res*2
        # Preserve origin and map frame; a 2x2 coarse cell starts at same world location.
        dst.data=out.ravel().astype(int).tolist()
        self.pub.publish(dst)
        signature=(dst.info.width,dst.info.height,int((out==0).sum()),int((out<0).sum()))
        if signature!=self.last_signature:
            self.get_logger().info(
                f"5cm {msg.info.width}x{msg.info.height} -> 10cm {dst.info.width}x{dst.info.height}; "
                f"known_free={signature[2]}, unknown={signature[3]}")
            self.last_signature=signature

def main():
    guard()
    rclpy.init()
    node=Adapter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=="__main__":
    main()
