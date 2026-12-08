#!/usr/bin/env python3
"""Simulation-only velocity safety gate.

Same stop rules, same numbers (NOT relaxed):
  obstacle_near: min range with |bearing in base_link| < 0.65 rad below 0.30 m, or any range below 0.22 m
  insufficient_lidar: < 15 forward or < 50 valid rays
  missing_or_stale_sensor: odom/scan older than 0.8 s, TF map->base_link older than 2 s (sim time)
  invalid_or_stale_command: profile-dependent velocities; robot profile [0, 0.121]/0.501, Hospital [-0.351, 0.501]/1.901, stock [0, 0.261]/1.001
  command_lease_expired: no command for 0.60 s after the first one
Not modelled: battery/dock/hazard/kidnap/wheel status (no Create3 firmware in sim).
Input: /fleet_preview_cmd_vel (Twist from Nav2/behaviours, like navigate_hb forwards). Output: /cmd_vel.
Arm/disarm: std_msgs/String on /sim_gate/cmd ('arm' | 'stop'). Status: JSON on /sim_gate/status (latched).
Once STOPPED it stays stopped until the next 'arm' (one lease per goal, as on the robot)."""
import json, math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class SimGate(Node):
    def __init__(self):
        super().__init__('sim_gate')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.buf = Buffer(); self.tl = TransformListener(self.buf, self)
        self.seen = {}; self.latest = {}
        self.create_subscription(Odometry, '/odom', lambda m: self._cb('odom', m), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', lambda m: self._cb('scan', m), qos_profile_sensor_data)
        self.create_subscription(Twist, '/fleet_preview_cmd_vel', self._cmd, 10)
        self.create_subscription(String, '/sim_gate/cmd', self._ctl, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.spub = self.create_publisher(String, '/sim_gate/status', QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        import os
        profile = os.getenv('GD2_NAV_PROFILE', 'dwb')
        if profile not in ('dwb', 'hospital', 'stock') or int(os.getenv('ROS_DOMAIN_ID', '0')) != 98 or os.getenv('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('Simulation gate requires isolated GĐ2 domain 98 and a known profile')
        self.nav_profile = profile
        self.max_linear = {'hospital':0.501, 'stock':0.261, 'dwb':0.121}[profile]
        self.min_linear = -0.351 if profile == 'hospital' else 0.0
        self.max_angular = {'hospital':1.901, 'stock':1.001, 'dwb':0.501}[profile]
        self.armed = False; self.started = None; self.last_cmd = None; self.reason = 'startup'
        self.stop_scan = None; self.n_cmd = 0
        self.create_timer(0.05, self._tick)
        self._status('IDLE')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _cb(self, k, m):
        self.latest[k] = m; self.seen[k] = self.now()

    def _status(self, st, **kw):
        self.spub.publish(String(data=json.dumps(dict(status=st, armed=self.armed, reason=self.reason, t=self.now(), **kw))))

    def preflight(self):
        now = self.now()
        if any(now - self.seen.get(k, -1e9) > .8 for k in ('odom', 'scan')):
            return 'missing_or_stale_sensor', None
        try:
            t = self.buf.lookup_transform('map', 'base_link', Time())
            st = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
            if st > 0 and abs(now - st) > 2:
                return 'missing_or_stale_sensor', None
        except Exception:
            return 'missing_or_stale_sensor', None
        scan = self.latest['scan']
        try:
            q = self.buf.lookup_transform('base_link', scan.header.frame_id, Time()).transform.rotation
            yoff = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        except Exception:
            return 'missing_or_stale_sensor', None
        fwd = []; side = []; worst = None
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or not scan.range_min <= r <= scan.range_max:
                continue
            th = scan.angle_min + i * scan.angle_increment + yoff; th = math.atan2(math.sin(th), math.cos(th))
            side.append(r)
            if abs(th) < .65:
                fwd.append(r)
            if worst is None or r < worst[0]:
                worst = (r, th)
        if len(fwd) < 15 or len(side) < 50:
            return 'insufficient_lidar', None
        if min(fwd) < .30 or min(side) < .22:
            return 'obstacle_near', dict(min_forward=round(min(fwd), 3), min_all=round(min(side), 3),
                                         worst_bearing_rad=round(worst[1], 3))
        return None, None

    def stop(self, reason, detail=None):
        for _ in range(3):
            self.pub.publish(Twist())
        self.armed = False; self.reason = reason
        self._status('STOPPED', detail=detail, cmd_count=self.n_cmd)

    def _ctl(self, msg):
        if msg.data == 'arm':
            r, d = self.preflight()
            if r:
                self.reason = r; self._status('REFUSED', detail=d); return
            self.armed = True; self.started = None; self.last_cmd = None; self.reason = None; self.n_cmd = 0
            self._status('READY')
        elif msg.data == 'stop' and self.armed:
            self.stop('operator_stop')

    def _cmd(self, m):
        if not self.armed:
            return
        v, w = m.linear.x, m.angular.z
        if not (math.isfinite(v) and math.isfinite(w)) or not self.min_linear <= v <= self.max_linear or abs(w) > self.max_angular:
            self.stop('invalid_or_stale_command', dict(v=v, w=w)); return
        self.last_cmd = self.now(); self.started = self.started or self.last_cmd; self.n_cmd += 1
        self.pub.publish(m)

    def _tick(self):
        if not self.armed:
            return
        r, d = self.preflight()
        if r:
            self.stop(r, d); return
        if self.started is not None and self.now() - self.last_cmd > .60:
            self.stop('command_lease_expired')


def main():
    rclpy.init(); rclpy.spin(SimGate())


if __name__ == '__main__':
    main()
