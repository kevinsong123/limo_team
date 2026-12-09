"""Bounded, forward-only bicycle-lattice local planning on an inflated costmap.

Pure Python (no ROS dependency). It is a limited local fallback, not a full
optimal-control planner; failure is an explicit stop, never a straight guess.
"""
import heapq
import math
import numpy as np

from .common import bicycle_step, wrap


def _point_free(x, y, walk, raster):
    c=int(math.floor((x-raster.origin_x)/raster.resolution))
    r=walk.shape[0]-1-int(math.floor((y-raster.origin_y)/raster.resolution))
    return 0 <= r < walk.shape[0] and 0 <= c < walk.shape[1] and bool(walk[r,c])


def _cell(x, y, raster):
    return (int(round((x-raster.origin_x)/.17)),
            int(round((y-raster.origin_y)/.17)))


def hybrid_detour(start, goal, goal_heading, walk, raster, clearance=None,
                  wheelbase=.24, max_steer=.42, step=.22, max_nodes=4500,
                  avoid_penalty=None, steering_bias=0.0, clearance_weight=0.05):
    """Find a car-turnable LOCAL path from (x,y,yaw) to a global-line goal.

    Motion primitives use steering angles (-max, -half, 0, half, max).
    The car drives forward only; reverse is deliberately excluded for racing.
    """
    x0,y0,yaw0=(float(start[0]),float(start[1]),float(start[2]))
    gx,gy=(float(goal[0]),float(goal[1]))
    if not (_point_free(x0,y0,walk,raster) and _point_free(gx,gy,walk,raster)):
        return None
    if math.hypot(gx-x0,gy-y0)<.7:
        return None
    angle_bins=24
    steers=(-max_steer,-max_steer*.5,0.,max_steer*.5,max_steer)
    def key(x,y,yaw):
        return _cell(x,y,raster)+(int(round((wrap(yaw)%(2*math.pi))/(2*math.pi/angle_bins)))%angle_bins,)
    def h(x,y,yaw):
        d=math.hypot(gx-x,gy-y)
        return d + .14*abs(wrap(goal_heading-yaw))
    states=[(x0,y0,yaw0,-1,0.0,0)]
    best={key(x0,y0,yaw0):0.0}
    pq=[(h(x0,y0,yaw0),0.,0)]
    seen=0
    while pq and seen<max_nodes:
        _,g,node=heapq.heappop(pq)
        x,y,yaw,parent,g0,old_steer=states[node]
        if g>g0+1e-7:continue
        if g>best.get(key(x,y,yaw),float('inf'))+1e-7:continue
        seen+=1
        if (math.hypot(gx-x,gy-y)<.24 and
                abs(wrap(goal_heading-yaw))<.65):
            out=[];cur=node
            while cur>=0:
                p=states[cur]
                out.append((p[0],p[1]));cur=p[3]
            out.reverse()
            return np.asarray(out,dtype=float)
        if g>math.hypot(gx-x0,gy-y0)*3.0+2.0:
            continue
        for steer in steers:
            xx,yy,hh=x,y,yaw
            feasible=True
            for _ in range(4):
                xx,yy,hh=bicycle_step(xx,yy,hh,1.0,steer,step/4.,wheelbase)
                if not _point_free(xx,yy,walk,raster):
                    feasible=False;break
            if not feasible:continue
            k=key(xx,yy,hh)
            # Prefer gentle steering and a little clearance. Still favor progress.
            ng=g+step+.018*(abs(steer)/max_steer)+.012*abs(steer-old_steer)
            if clearance is not None:
                row=walk.shape[0]-1-int(math.floor((yy-raster.origin_y)/raster.resolution))
                col=int(math.floor((xx-raster.origin_x)/raster.resolution))
                if 0<=row<walk.shape[0] and 0<=col<walk.shape[1]:
                    dist=float(clearance[row,col])*raster.resolution
                    ng+=step*max(0.,float(clearance_weight))/max(.10,dist)
            # Recovery: bias exploration away from previously failed routes,
            # but never mark an otherwise free area safe solely via a score.
            if avoid_penalty is not None:
                row=walk.shape[0]-1-int(math.floor((yy-raster.origin_y)/raster.resolution))
                col=int(math.floor((xx-raster.origin_x)/raster.resolution))
                if 0<=row<walk.shape[0] and 0<=col<walk.shape[1]:
                    ng+=step*1.8*float(avoid_penalty[row,col])
            if steering_bias:
                ng+=step*.09*max(0.,-steering_bias*steer/max_steer)
            if ng>=best.get(k,float('inf'))-1e-7:continue
            best[k]=ng
            states.append((xx,yy,hh,node,ng,steer))
            ix=len(states)-1
            heapq.heappush(pq,(ng+1.15*h(xx,yy,hh),ng,ix))
    return None
