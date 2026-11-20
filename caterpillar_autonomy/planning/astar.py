"""8-connected A* on binary occupancy. Unknown and inflated cells are blocked by default."""
import heapq, math
import numpy as np

def inflate_obstacles(grid_binary, radius_cells=2, unknown_blocked=True):
    b=np.asarray(grid_binary)
    blocked=(b==2)|((b==0)&bool(unknown_blocked))
    radius=max(0,int(radius_cells))
    if radius==0:return blocked
    out=blocked.copy(); h,w=b.shape
    for dy in range(-radius,radius+1):
        for dx in range(-radius,radius+1):
            if dx*dx+dy*dy>radius*radius:continue
            src_r0=max(0,-dy);src_r1=min(h,h-dy);src_c0=max(0,-dx);src_c1=min(w,w-dx)
            dst_r0=src_r0+dy;dst_r1=src_r1+dy;dst_c0=src_c0+dx;dst_c1=src_c1+dx
            out[dst_r0:dst_r1,dst_c0:dst_c1]|=blocked[src_r0:src_r1,src_c0:src_c1]
    return out

def astar_grid(binary_grid,start_rc,goal_rc,radius_cells=2,unknown_blocked=True,turn_cost=0.08):
    blocked=inflate_obstacles(binary_grid,radius_cells,unknown_blocked)
    h,w=blocked.shape; start=tuple(map(int,start_rc));goal=tuple(map(int,goal_rc))
    for p in (start,goal):
        if not(0<=p[0]<h and 0<=p[1]<w) or blocked[p]:return None
    dirs=[(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]
    q=[(0.0,start)];g={start:0.0};came={};heading={start:None}
    while q:
        _,cur=heapq.heappop(q)
        if cur==goal:
            path=[cur]
            while cur in came:cur=came[cur];path.append(cur)
            return list(reversed(path))
        for dr,dc in dirs:
            nxt=(cur[0]+dr,cur[1]+dc)
            if not(0<=nxt[0]<h and 0<=nxt[1]<w) or blocked[nxt]:continue
            step=math.sqrt(2) if dr and dc else 1.0
            prev=heading[cur]; angle=math.atan2(dr,dc); penalty=0.0 if prev is None else turn_cost*abs((angle-prev+math.pi)%(2*math.pi)-math.pi)
            ng=g[cur]+step+penalty
            if ng<g.get(nxt,float('inf')):
                came[nxt]=cur;g[nxt]=ng;heading[nxt]=angle
                heur=math.hypot(goal[0]-nxt[0],goal[1]-nxt[1]);heapq.heappush(q,(ng+heur,nxt))
    return None
