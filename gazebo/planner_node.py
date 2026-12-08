"""ROS 2 simulation-only controller for the shared exploration methods."""
import argparse
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from action_msgs.msg import GoalStatus

CAP_S=575.7692307692307
SCALE=.26/.30


def require_simulation():
    if os.environ.get("ROS_DOMAIN_ID")!="98" or os.environ.get("ROS_LOCALHOST_ONLY")!="1" or os.environ.get("GZ_IP")!="127.0.0.1":
        raise RuntimeError("Requires isolated local Gazebo domain 98")


def write_json(path,value):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value,allow_nan=False))
    os.replace(str(tmp),str(path))


def stamp_s(stamp):
    return stamp.sec+stamp.nanosec*1e-9


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def grid_frame(msg):
    i=msg.info
    if abs(i.resolution-.1)>1e-6 or abs(i.origin.orientation.z)>1e-5 or abs(i.origin.orientation.w-1)>1e-5:
        raise ValueError("Expected unrotated 10 cm policy map")
    if msg.header.frame_id!="map":
        raise ValueError("Expected map frame")
    return [int(i.height),int(i.width),float(i.origin.position.x),float(i.origin.position.y),float(i.resolution)]


def rc_from_xy(frame,x,y):
    h,w,ox,oy,res=frame
    return (int(math.floor((y-oy)/res)),int(math.floor((x-ox)/res)))


def xy_from_rc(frame,rc):
    h,w,ox,oy,res=frame
    return (ox+(int(rc[1])+.5)*res,oy+(int(rc[0])+.5)*res)


def map_array(msg):
    raw=np.asarray(msg.data,dtype=np.int16).reshape(msg.info.height,msg.info.width)
    return np.where(raw<0,.5,np.where(raw==0,0.,1.)).astype(np.float32)


class ExplorationNode(Node):
    def __init__(self,method,session,out):
        super().__init__("exploration_planner")
        self.set_parameters([rclpy.parameter.Parameter("use_sim_time",rclpy.Parameter.Type.BOOL,True)])
        self.method=method;self.session=session;self.out=out
        self.buf=Buffer();self.listener=TransformListener(self.buf,self)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.policy_map=None;self.raw_map=None
        self.create_subscription(OccupancyGrid,"/map",lambda m:setattr(self,"raw_map",m),qos)
        self.create_subscription(OccupancyGrid,"/mapex/map",lambda m:setattr(self,"policy_map",m),qos)
        self.create_subscription(LaserScan,"/scan",self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,"/odom",self.on_odom,qos_profile_sensor_data)
        self.gate=self.create_publisher(String,"/sim_gate/cmd",10)
        self.create_subscription(String,"/sim_gate/status",self.on_gate,qos)
        self.navigator=ActionClient(self,NavigateToPose,"navigate_to_pose")
        self.path_client=ActionClient(self,ComputePathToPose,"compute_path_to_pose")
        self.epoch=None;self.scans=0;self.odom0=None;self.odom=None
        self.state="startup";self.done=False;self.goal=None;self.handle=None
        self.request_id=0;self.request_frame=None;self.pending_wall=None
        self.excluded=[];self.target=None;self.terminal=None;self.arm_sim=None
        self.boot_wall=time.monotonic();self.start_wall=None
        self.timer=self.create_timer(.1,self.step)

    def sim(self):
        return self.get_clock().now().nanoseconds*1e-9

    def on_scan(self,msg):
        if self.done:return
        if len(msg.ranges)!=1080 or float(msg.range_max)<11.99:
            self.finish("unexpected_lidar");return
        if self.epoch is None:self.epoch=stamp_s(msg.header.stamp)
        self.scans+=1

    def on_odom(self,msg):
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        self.odom=(float(p.x),float(p.y),yaw(q))
        if self.odom0 is None:self.odom0=self.odom

    def on_gate(self,msg):
        if self.done:return
        try:r=json.loads(msg.data)
        except ValueError:self.finish("invalid_gate_status");return
        if self.state=="arming":
            if self.arm_sim is not None and float(r.get("t",-1))<self.arm_sim:return
            if r.get("status")=="READY":self.send_goal()
            elif r.get("status") in ("REFUSED","STOPPED"):self.finish("gate_"+str(r.get("reason")))
        elif self.state in ("sending","navigating") and r.get("status") in ("REFUSED","STOPPED"):
            self.finish("gate_"+str(r.get("reason")))

    def log(self,event):
        event=dict(event,method=self.method,sim_s=self.sim())
        with (self.out/"decisions.jsonl").open("a") as f:f.write(json.dumps(event,allow_nan=False)+"\n")

    def stop_gate(self):
        self.gate.publish(String(data="stop"))

    def finish(self,reason):
        if self.done:return
        self.done=True;self.state="terminal";self.terminal=reason
        self.stop_gate()
        if self.handle is not None:
            self.handle.cancel_goal_async()
        (self.session/"stop").touch()
        write_json(self.out/"terminal.json",dict(method=self.method,reason=reason,episode_start_sim=self.epoch,sim_s=self.sim()))
        self.get_logger().info("Exploration ended: "+reason)

    def pose(self):
        try:t=self.buf.lookup_transform("map","base_link",Time())
        except Exception:return None
        if abs(self.sim()-stamp_s(t.header.stamp))>2:return None
        return (t.transform.translation.x,t.transform.translation.y)

    def request(self):
        frame=grid_frame(self.policy_map)
        obs=map_array(self.policy_map)
        xy=self.pose()
        if xy is None:return
        rc=rc_from_xy(frame,*xy)
        if not (0<=rc[0]<obs.shape[0] and 0<=rc[1]<obs.shape[1]):return
        self.request_id+=1
        name="snapshot_%06d.npz"%self.request_id
        np.savez_compressed(str(self.session/name),obs=obs,robot=np.asarray(rc,dtype=np.int64))
        self.request_frame=frame
        excluded=[rc_from_xy(frame,*v) for v in self.excluded]
        tick=min(499.,max(0.,(self.sim()-self.epoch)*SCALE))
        write_json(self.session/"request.json",dict(id=self.request_id,file=name,frame=frame,tick=tick,excluded=excluded))
        self.state="planning";self.pending_wall=time.monotonic()

    def valid_target(self,xy):
        frame=grid_frame(self.policy_map);obs=map_array(self.policy_map)
        r,c=rc_from_xy(frame,*xy)
        if not (0<=r<obs.shape[0] and 0<=c<obs.shape[1]):return False
        if obs[r,c]!=0:return False
        # Same 7x7 obstacle inflation as the planner, checked again on latest map.
        if np.any(obs[max(0,r-3):r+4,max(0,c-3):c+4]==1):return False
        pose=self.pose()
        return pose is not None and math.hypot(pose[0]-xy[0],pose[1]-xy[1])>=1.

    def check_response(self):
        p=self.session/"response.json"
        if not p.is_file():return
        d=json.loads(p.read_text())
        if d["id"]!=self.request_id:return
        if "error" in d:
            self.log({"error":d["error"]});self.finish("planner_error");return
        result=d["result"]
        self.log(dict(result,decision=self.request_id))
        if result["goal_rc"] is None:
            self.finish(result.get("reason","no_feasible_goal"));return
        xy=xy_from_rc(self.request_frame,result["goal_rc"])
        if not self.valid_target(xy):
            self.excluded.append(xy);self.state="idle";return
        self.target=xy
        pose=PoseStamped()
        pose.header.frame_id="map"
        pose.header.stamp=self.get_clock().now().to_msg()
        pose.pose.position.x,pose.pose.position.y=xy
        pose.pose.orientation.w=1.
        self.goal=NavigateToPose.Goal();self.goal.pose=pose
        path=ComputePathToPose.Goal();path.goal=pose;path.planner_id="GridBased";path.use_start=False
        self.state="path_check";self.pending_wall=time.monotonic()
        self.path_client.send_goal_async(path).add_done_callback(self.path_response)

    def path_response(self,future):
        try:h=future.result()
        except Exception:self.finish("path_request_failed");return
        if self.done:
            if h is not None and h.accepted:h.cancel_goal_async()
            return
        if not h.accepted:self.reject_target();return
        h.get_result_async().add_done_callback(self.path_result)

    def path_result(self,future):
        if self.done:return
        try:r=future.result()
        except Exception:self.finish("path_result_failed");return
        if r.status!=GoalStatus.STATUS_SUCCEEDED or not r.result.path.poses or not self.valid_target(self.target):
            self.reject_target();return
        self.state="arming";self.pending_wall=time.monotonic();self.arm_sim=self.sim()
        self.gate.publish(String(data="arm"))

    def send_goal(self):
        if self.done:return
        if not self.valid_target(self.target):
            self.reject_target();return
        self.state="sending";self.pending_wall=time.monotonic()
        self.navigator.send_goal_async(self.goal).add_done_callback(self.goal_response)

    def goal_response(self,future):
        try:h=future.result()
        except Exception:self.finish("navigation_request_failed");return
        if self.done:
            if h is not None and h.accepted:h.cancel_goal_async()
            return
        if not h.accepted:self.reject_target();return
        self.handle=h;self.state="navigating"
        h.get_result_async().add_done_callback(self.goal_result)

    def goal_result(self,future):
        if self.done:return
        try:r=future.result()
        except Exception:self.finish("navigation_result_failed");return
        self.handle=None
        status=int(r.status)
        self.log(dict(event="navigation_result",status=status,target_xy=self.target))
        if status!=GoalStatus.STATUS_SUCCEEDED:self.reject_target()
        else:
            self.state="idle";self.stop_gate()

    def reject_target(self):
        if self.done:return
        self.state="idle";self.stop_gate()
        if self.target is not None:self.excluded.append(self.target)
        self.log(dict(event="goal_rejected",target_xy=self.target))

    def step(self):
        if self.done:return
        now=self.sim()
        if self.epoch is not None and now-self.epoch>=CAP_S:
            self.finish("time_cap");return
        if self.state=="startup":
            if time.monotonic()-self.boot_wall>180:
                self.finish("startup_timeout");return
            if self.scans<3 or self.policy_map is None or self.raw_map is None or self.odom0 is None or self.odom is None or self.pose() is None:
                return
            if not (self.navigator.server_is_ready() and self.path_client.server_is_ready() and (self.session/"ready.json").exists()):return
            if abs(self.raw_map.info.resolution-.05)>1e-6:
                self.finish("slam_resolution_mismatch");return
            grid_frame(self.policy_map)
            d=math.hypot(self.odom[0]-self.odom0[0],self.odom[1]-self.odom0[1])
            angle=math.atan2(math.sin(self.odom[2]-self.odom0[2]),math.cos(self.odom[2]-self.odom0[2]))
            if d>.03 or abs(angle)>.05:
                self.finish("unexpected_startup_motion");return
            self.state="idle";self.start_wall=time.monotonic()
        if self.state=="idle":
            self.request()
        elif self.state=="planning":
            if time.monotonic()-self.pending_wall>300:self.finish("planner_timeout")
            else:self.check_response()
        elif self.state in ("arming","path_check","sending"):
            if time.monotonic()-self.pending_wall>30:self.finish("navigation_handshake_timeout")


def main():
    require_simulation()
    p=argparse.ArgumentParser()
    p.add_argument("--method",required=True,choices=("mapex","mtp","set"))
    p.add_argument("--session",required=True,type=Path)
    p.add_argument("--output",required=True,type=Path)
    args=p.parse_args()
    rclpy.init(args=[])
    node=ExplorationNode(args.method,args.session,args.output)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node,timeout_sec=.1)
            elapsed=time.monotonic()-node.boot_wall
            if node.state=="startup" and elapsed>180:node.finish("startup_timeout")
            elif elapsed>1800:node.finish("wall_timeout")
    except KeyboardInterrupt:
        node.finish("operator_stop")
    except Exception as exc:
        node.get_logger().error(repr(exc));node.finish("runtime_error");raise
    finally:
        if not node.done:node.finish("operator_stop")
        deadline=time.monotonic()+2
        while rclpy.ok() and time.monotonic()<deadline:
            node.stop_gate()
            rclpy.spin_once(node,timeout_sec=.1)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=="__main__":
    main()
