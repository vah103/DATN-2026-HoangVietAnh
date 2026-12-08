#!/usr/bin/env python3
"""Simulation-only LaserScan no-echo normalization for SLAM.

Raw /scan (12m lidar) is preserved for Nav2, MapEx and visual inspection.
For slam_toolbox only, +inf means the 12m ray saw no obstacle. Substitute
a finite 12m no-hit sentinel; slam_toolbox uses a *strictly shorter* mapping
range threshold (11.99m), so free space is traced until the 11.99m horizon,
without creating a false occupied end cell.
"""
import math
import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

class Normalizer(Node):
    def __init__(self):
        super().__init__('gd2_scan_nohit_free')
        if int(os.environ.get('ROS_DOMAIN_ID','0'))!=98 or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
            raise RuntimeError('GĐ2 simulation-only adapter requires domain 98/localhost')
        self.pub=self.create_publisher(LaserScan,'/scan_slam',qos_profile_sensor_data)
        self.sub=self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.n=0
    def on_scan(self,s):
        valid_range_max=float(s.range_max)
        # All of the sensor's genuine finite observations remain unchanged.
        # Invalid nan/-inf rays remain invalid and are not claimed as free.
        # Static diagnostic only. Karto discards r >= sensor range_max, so
        # 12.000m was not traced. 11.995 is below 12.0 and above 11.99
        # SLAM occupancy threshold: trace free cells, do not add obstacle hit.
        if not math.isclose(valid_range_max, 12.0, abs_tol=1e-6):
            raise RuntimeError(f'Unexpected LiDAR range_max={valid_range_max}; trial requires 12.0')
        nohit_sentinel=11.995
        new=[nohit_sentinel if math.isinf(r) and r>0 else r for r in s.ranges]
        count=sum(math.isinf(r) and r>0 for r in s.ranges)
        s.ranges=new
        self.pub.publish(s)
        self.n+=1
        if self.n==1 or self.n%100==0:
            self.get_logger().info(f'nohit_adapter: {count}/{len(new)} +inf rays sentinel=11.995m (<12m sensor, >11.99m map threshold); raw /scan unchanged')
def main():
    rclpy.init()
    n=Normalizer()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__': main()
