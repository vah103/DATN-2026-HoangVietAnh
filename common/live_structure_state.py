"""Align the previous SET label image when SLAM grows its map.

Only integral translations on the same metric grid are supported. No labels
are interpolated and no world-frame transform is inferred.
"""
import math
import numpy as np


def align_state(state, old_frame, new_frame):
    if state is None or old_frame is None:
        return None
    if old_frame == new_frame:
        return state
    if len(old_frame) not in (5, 6) or len(new_frame) != len(old_frame):
        return None
    oh, ow, ox, oy, res = old_frame[:5]
    nh, nw, nx, ny, nres = new_frame[:5]
    angle = old_frame[5] if len(old_frame) == 6 else 0.
    na = new_frame[5] if len(new_frame) == 6 else 0.
    if not math.isclose(res, nres, rel_tol=0, abs_tol=1e-6) or abs(math.atan2(math.sin(angle-na), math.cos(angle-na))) > 1e-6:
        return None
    # Old cell (0,0) in the new grid.
    dx, dy = ox-nx, oy-ny
    dr = (-math.sin(angle)*dx + math.cos(angle)*dy)/res
    dc = (math.cos(angle)*dx + math.sin(angle)*dy)/res
    r, c = int(round(dr)), int(round(dc))
    if abs(dr-r)>1e-4 or abs(dc-c)>1e-4:
        return None
    old = np.asarray(state["lab_full"])
    if old.shape != (oh,ow):
        raise ValueError("Previous structure labels do not match their frame")
    new = np.zeros((nh,nw),dtype=old.dtype)
    r0,r1=max(0,r),min(nh,r+oh)
    c0,c1=max(0,c),min(nw,c+ow)
    if r1>r0 and c1>c0:
        new[r0:r1,c0:c1]=old[r0-r:r1-r,c0-c:c1-c]
    result=dict(state)
    result["lab_full"]=new
    return result
