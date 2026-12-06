"""Collision-checked empty-arm return in the existing MuJoCo scene."""
import copy
import time
import mujoco
import numpy as np


class EmptyArmPlanner:
    def __init__(self,demo):
        self.demo=demo
        self.model=copy.copy(demo.model)
        self.data=mujoco.MjData(self.model)
        self.data.qpos[:]=demo.data.qpos
        self.base=self.data.qpos.copy()
        self.qa=demo.arm_q
        self.lower=self.model.jnt_range[demo.arm_j,0]+.002
        self.upper=self.model.jnt_range[demo.arm_j,1]-.002
        self.arm_bodies={b for b in range(self.model.nbody) if
            (self.model.body(b).name or '').startswith(tuple(demo.arm_side+'_'+s for s in ('shoulder','elbow','wrist','hand')))}
        self.arm_geoms={g for g in range(self.model.ngeom) if self.model.geom_bodyid[g] in self.arm_bodies and self.model.geom_contype[g]}
        for g in self.arm_geoms:self.model.geom_margin[g]=.008
        self.table_geoms = {self.model.geom(name).id for name in {'table', demo.support_geom_name}}
        self.allow={}
        self._contacts(demo.data.qpos[self.qa])
        for con in self.data.contact:
            if con.geom1 in self.arm_geoms or con.geom2 in self.arm_geoms:
                pair=tuple(sorted((int(con.geom1),int(con.geom2))))
                self.allow[pair]=min(self.allow.get(pair,self.threshold(pair)),float(con.dist)-.0002)
        self.checks=0
        self.deadline=time.perf_counter()+8.

    def _contacts(self,q):
        self.data.qpos[:]=self.base
        self.data.qpos[self.qa]=q
        mujoco.mj_kinematics(self.model,self.data)
        mujoco.mj_comPos(self.model,self.data)
        mujoco.mj_collision(self.model,self.data)

    def threshold(self,pair):
        names=[self.model.body(self.model.geom_bodyid[g]).name or 'world' for g in pair]
        if any(name.endswith('cola_can') for name in names):return .006
        if self.table_geoms.intersection(pair):return .002
        return -.001

    def valid(self,q):
        self.checks+=1
        self._contacts(q)
        for con in self.data.contact:
            if con.geom1 not in self.arm_geoms and con.geom2 not in self.arm_geoms:continue
            pair=tuple(sorted((int(con.geom1),int(con.geom2))))
            if con.dist<self.allow.get(pair,self.threshold(pair)):return False
        return True

    def edge(self,a,b):
        count=max(1,int(np.ceil(np.max(np.abs(b-a))/.035)))
        return all(self.valid(a+(b-a)*u) for u in np.linspace(0,1,count+1))

    def plan(self,start,goal,guides):
        start=np.clip(start,self.lower,self.upper);goal=np.clip(goal,self.lower,self.upper)
        if not self.valid(goal):raise RuntimeError('Rest pose is obstructed')
        # Prefer direct return or already traversed, raised approach postures.
        candidates=[[start,goal]]
        for q in reversed(guides):candidates.append([start,np.clip(q,self.lower,self.upper),goal])
        for path in candidates:
            if time.perf_counter()>self.deadline:break
            if all(self.edge(a,b) for a,b in zip(path,path[1:])):return path
        rng=np.random.default_rng(42)
        trees=[[(start,-1)],[(goal,-1)]]
        def near(tree,q):return int(np.argmin([np.sum((n[0]-q)**2) for n in tree]))
        def extend(tree,q):
            parent=near(tree,q);a=tree[parent][0];delta=q-a
            b=a+delta*min(1.,.25/max(np.linalg.norm(delta),1e-9))
            if not self.edge(a,b):return None
            tree.append((b,parent));return len(tree)-1
        def chain(tree,i):
            path=[]
            while i>=0:
                q,i=tree[i];path.append(q)
            return path[::-1]
        for iteration in range(2500):
            if time.perf_counter()>self.deadline:break
            side=iteration%2;a,b=trees[side],trees[1-side]
            if rng.random()<.25:q=b[0][0]
            elif rng.random()<.8:q=np.clip((start+goal)/2+rng.normal(0,.75,len(start)),self.lower,self.upper)
            else:q=rng.uniform(self.lower,self.upper)
            ia=extend(a,q)
            if ia is None:continue
            for _ in range(60):
                ib=extend(b,a[ia][0])
                if ib is None:break
                if np.linalg.norm(b[ib][0]-a[ia][0])<1e-6:
                    path=chain(a,ia)+chain(b,ib)[::-1][1:]
                    if side:path=path[::-1]
                    # Greedily shortcut the collision-free joint path.
                    result=[path[0]];i=0
                    while i<len(path)-1:
                        j=len(path)-1
                        while j>i+1 and not self.edge(path[i],path[j]):j-=1
                        result.append(path[j]);i=j
                    return result
        raise RuntimeError('No collision-free empty-arm return path found')
