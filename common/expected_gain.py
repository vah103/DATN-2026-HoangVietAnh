"""Shared float64 expected-free gain and BFS traversability."""
import numpy as np
def expected_free(mean):
    m=np.asarray(mean,dtype=np.float64)
    if not np.isfinite(m).all():
        raise ValueError("nonfinite LaMa mean")
    return np.clip(1.0-m,0.0,1.0)
def gain_fields(obs,p):
    p=np.asarray(p,dtype=np.float64)
    gr,gc=np.nonzero((obs==0.5)&(p>0))
    gid=np.full(obs.shape,-1,dtype=np.int32)
    gid[gr,gc]=np.arange(len(gr),dtype=np.int32)
    return gid,gr,gc,p[gr,gc]
def travel_mask(obs,p,plan_finite,robot,p_trav=0.5):
    trav=np.asarray(plan_finite,bool)&((obs==0)|((obs==0.5)&(p>=p_trav)))
    trav[robot]=True
    return trav
