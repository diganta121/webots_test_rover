import numpy as np
from mapping.occupancy_grid import OccupancyGrid
from planning.astar import astar_grid
from planning.route_smoother import smooth_path_collision_checked

def test_grid_updates_and_roundtrip(tmp_path):
    g=OccupancyGrid(0.1,100,100,(-5,-5));g.update_rays((0,0),[0],[1.0])
    r,c=g.world_to_cell(1.0,0.0);assert g.logodds[r,c]>0
    p=tmp_path/'grid.npz';g.save(p);h=OccupancyGrid.load(p);assert np.allclose(g.logodds,h.logodds)

def test_astar_returns_path():
    b=np.ones((20,20),dtype=np.uint8);b[5:15,10]=2;b[9,10]=1
    p=astar_grid(b,(1,1),(18,18),radius_cells=0,unknown_blocked=True)
    assert p and p[0]==(1,1) and p[-1]==(18,18)

def test_spline_collision_fallback():
    pts=[(0,0),(1,0),(2,0)]
    out,ok=smooth_path_collision_checked(pts,lambda x,y: abs(x-1.0)<0.15 and abs(y)<0.1)
    assert not ok and np.allclose(out,pts)
