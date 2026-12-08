"""KTH native MapEx goal validity plus A*; never relocate a goal."""
import numpy as np
import pyastar2d
class NativeGoalFeasibility(object):
    def __init__(self,observed,grid,robot,ppm,min_goal_distance_m=1.0,max_offset_m=0.0):
        assert max_offset_m==0.0
        self.grid=np.asarray(grid)
        self.robot=np.asarray(robot,dtype=np.int64)
        self.min_dist=float(ppm)*float(min_goal_distance_m)
    def resolve(self,requested):
        q=np.asarray(requested,dtype=np.int64).reshape(2)
        r,c=map(int,q)
        diag=dict(requested_rc=q.tolist(),selected_rc=None,result="rejected",reason=None,replaced=False,path_cells=None)
        if not (0<=r<self.grid.shape[0] and 0<=c<self.grid.shape[1]):
            diag["reason"]="outside_grid"
        elif not np.isfinite(self.grid[r,c]):
            diag["reason"]="nonfinite_cost"
        elif np.linalg.norm(q-self.robot)<self.min_dist:
            diag["reason"]="too_close"
        else:
            path=pyastar2d.astar_path(self.grid,self.robot,q,allow_diagonal=False)
            if path is not None:
                diag.update(selected_rc=q.tolist(),result="unchanged",reason="native_feasible",path_cells=int(len(path)-1))
                return q.copy(),path,diag
            diag["reason"]="no_astar_path"
        return None,None,diag
