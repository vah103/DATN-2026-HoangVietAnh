"""MapEx frontier ranking: variance gain divided by Euclidean distance."""
import numpy as np
from common.variance_gain import gain_fields, variance_visibility

def score_frontiers(frontiers, robot, obs_full, mean_full, var_full, pad, pad_h, pad_w, ray_range=200):
    pts=np.asarray(frontiers,dtype=np.int64).reshape(-1,2)
    robot=np.asarray(robot,dtype=np.int64)
    h,w=np.asarray(obs_full).shape
    H,W=h-2*pad,w-2*pad
    y,x=pad+pad_h,pad+pad_w
    obs=np.asarray(obs_full[pad:pad+H,pad:pad+W],dtype=np.float32)
    mean=np.asarray(mean_full[y:y+H,x:x+W],dtype=np.float32)
    v=var_full.detach().cpu().numpy() if hasattr(var_full,"detach") else np.asarray(var_full)
    var=np.asarray(v[y:y+H,x:x+W],dtype=np.float32)
    assert obs.shape==mean.shape==var.shape
    gid,gr,gc,gw=gain_fields(obs,var)
    vis=variance_visibility(mean,gid,ray_range=ray_range)
    dist=np.linalg.norm(pts-robot,axis=1)
    costs=np.zeros(len(pts),dtype=np.float64)
    ids=[]
    for i,p in enumerate(pts):
        rc=tuple(p-pad)
        a=vis.gain_ids(rc) if 0<=rc[0]<H and 0<=rc[1]<W else np.empty(0,dtype=np.int64)
        ids.append(a)
        # A zero-distance candidate is invalid in native goal validation; keep finite cost for logger.
        if dist[i]>0:
            costs[i]=-float(gw[a].sum())/dist[i]
    order=np.argsort(costs,kind="stable")
    def mask(i):
        # Native headless diagnostic mask, in LaMa-padded coordinates.
        m=np.zeros(np.asarray(mean_full).shape,dtype=bool)
        a=ids[i]
        m[y+gr[a],x+gc[a]]=True
        return m
    best=int(order[0]); third=int(order[2]) if len(order)>2 else None
    return pts,costs,mask(best),mask(third) if third is not None else None,best,third
