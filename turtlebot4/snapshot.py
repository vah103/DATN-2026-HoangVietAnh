"""Convert the real SLAM cache format to the fixed 10 cm planning grid."""
import base64
import math
import zlib
import numpy as np


def prepare(snapshot):
    m=snapshot["map"]
    resolution=float(m["resolution"])
    if not math.isclose(resolution,.05,rel_tol=0,abs_tol=1e-6) and not math.isclose(resolution,.10,rel_tol=0,abs_tol=1e-6):
        raise ValueError("Expected a 5 cm SLAM map or a 10 cm policy map")
    factor=int(round(.10/resolution))
    h,w=int(m["height"]),int(m["width"])
    if h<=0 or w<=0:
        raise ValueError("Empty SLAM grid")
    g=np.frombuffer(zlib.decompress(base64.b64decode(m["data"])),dtype=np.int8).reshape(h,w)
    if not np.isin(g, np.arange(-1,101)).all():
        raise ValueError("Invalid ROS occupancy values")
    H,W=(h+factor-1)//factor,(w+factor-1)//factor
    x=np.full((H*factor,W*factor),-1,np.int16);x[:h,:w]=g
    b=x.reshape(H,factor,W,factor)
    # Match the physical native adapter: positive occupancy wins over unknown.
    core=np.zeros((H,W),np.float32)
    core[np.any(b<0,axis=(1,3))]=.5
    core[np.any(b>0,axis=(1,3))]=1.
    o=m["origin"];q=o["orientation"]
    angle=math.atan2(2*(q["w"]*q["z"]+q["x"]*q["y"]),1-2*(q["y"]**2+q["z"]**2))
    ox,oy=float(o["position"]["x"]),float(o["position"]["y"])
    if not all(map(math.isfinite,(angle,ox,oy))):
        raise ValueError("Invalid map origin")
    frame=[H,W,ox,oy,.10,angle]
    p=snapshot["pose_in_map"]["position"]
    world=[float(p["x"]),float(p["y"])]
    rc=xy_to_rc(frame,*world)
    if not (0<=rc[0]<H and 0<=rc[1]<W):
        raise ValueError("Robot outside policy grid")
    return core,rc,frame,world


def xy_to_rc(frame,x,y):
    h,w,ox,oy,res,a=frame
    ca,sa=math.cos(a),math.sin(a)
    dx,dy=x-ox,y-oy
    return (int(math.floor((-sa*dx+ca*dy)/res)),
            int(math.floor((ca*dx+sa*dy)/res)))


def rc_to_xy(frame,rc):
    h,w,ox,oy,res,a=frame
    u,v=(int(rc[1])+.5)*res,(int(rc[0])+.5)*res
    ca,sa=math.cos(a),math.sin(a)
    return [ox+ca*u-sa*v,oy+sa*u+ca*v]
