"""Extract junction, endpoint and door candidates from the spatial structure."""
import numpy as np
from scipy import ndimage as ndi
from .structure import _nbr_count, S8

def generate_structure_nodes(topo):
    """Structural nodes of the spatial skeleton (union of the regions' skeleton_rc, spurs pruned):
    junctions (>= 3 skeleton 8-neighbours, one per 8-connected cluster), end points (1 neighbour) and the
    spatial doors.  Returns ([(r, c, kind)], info)."""
    region_id = np.asarray(topo.region_id)
    sk = np.zeros(region_id.shape, bool)
    for r in topo.regions:
        s = np.asarray(r['skeleton_rc']).reshape(-1, 2)
        if len(s):
            sk[s[:, 0], s[:, 1]] = True
    out = []
    if sk.any():
        nb = _nbr_count(sk)
        lab, n = ndi.label(sk & (nb >= 3), structure=S8)
        for i, sl in enumerate(ndi.find_objects(lab), 1):
            if sl is None:
                continue
            cells = np.argwhere(lab[sl] == i) + np.array([sl[0].start, sl[1].start])
            q = cells[int(np.argmax(nb[cells[:, 0], cells[:, 1]]))]
            out.append((int(q[0]), int(q[1]), 'junction'))
        for q in np.argwhere(sk & (nb == 1)):
            out.append((int(q[0]), int(q[1]), 'end'))
    for d in topo.doors:
        out.append((int(d['rc'][0]), int(d['rc'][1]), 'door'))
    info = {"skeleton_cells": int(sk.sum()),
            "nodes": {k: sum(1 for x in out if x[2] == k) for k in ('junction', 'end', 'door')}}
    return out, info
