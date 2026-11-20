import math
import numpy as np

def potential_field_command(goal_xy, obstacles_xy, max_speed=0.18, repulsion_radius=1.0,
                            attraction_gain=1.0, repulsion_gain=0.8):
    goal=np.asarray(goal_xy,dtype=float).reshape(2); force=attraction_gain*goal
    for obs in obstacles_xy:
        delta=np.asarray(obs,dtype=float).reshape(2); dist=float(np.linalg.norm(delta))
        if 1e-5<dist<repulsion_radius:
            away=-delta/dist; force+=repulsion_gain*(1.0/dist-1.0/repulsion_radius)/(dist*dist)*away
    mag=float(np.linalg.norm(force))
    if mag<1e-8:return 0.0,0.0
    force=force/min(1.0,mag/max_speed) if mag>max_speed else force
    yaw=math.atan2(float(force[1]),float(force[0]));speed=min(max_speed,float(np.linalg.norm(force)))
    # Convert desired body-frame direction to differential left/right fractions.
    turn=max(-1.0,min(1.0,yaw/0.9));forward=max(0.0,speed/max_speed)
    return max(-1,min(1,forward+0.5*turn)),max(-1,min(1,forward-0.5*turn))
