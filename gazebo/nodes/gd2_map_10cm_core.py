"""Pure conservative GĐ2 occupancy reduction (no ROS runtime)."""
import math
import numpy as np

def downsample(data, width, height, resolution):
    if not math.isclose(resolution, .05, abs_tol=1e-6):
        raise ValueError("GĐ2 expects source map at 0.05 m/cell")
    src = np.asarray(data, dtype=np.int16).reshape(height, width)
    H, W = (height + 1)//2, (width + 1)//2
    a = np.full((H*2, W*2), -1, dtype=np.int16)
    a[:height, :width] = src
    blocks = a.reshape(H, 2, W, 2)
    occ = (blocks > 25).any(axis=(1,3))
    unk = (blocks < 0).any(axis=(1,3))
    out = np.zeros((H,W), dtype=np.int8)
    out[unk] = -1
    out[occ] = 100
    # unknown padding on partial edge cells conservatively remains -1
    return out
