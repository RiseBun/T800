"""Saved-route simulation on its own map. Never publishes ROS goals or motion."""
import copy,hashlib,json,time
import numpy as np
from navigation_simulation import Simulation
from navigation_geometry import clearance_grid,plan


def route_signature(points):
    return hashlib.sha256(json.dumps([{k:p[k] for k in ['id','x','y','yaw']} for p in points],sort_keys=True).encode()).hexdigest()


class RouteSimulation:
    def __init__(self,grid,resolution,origin,points,name,map_key):
        if not points:raise ValueError('路线没有站点，请先采点并保存')
        self.points=copy.deepcopy(points);self.name=name;self.map_key=map_key;self.signature=route_signature(points)
        first=points[0];self.engine=Simulation(grid,resolution,origin,name,[first['x'],first['y'],first['yaw']])
        self.segments=[];self.index=0;self.completed=False;self.reached=[]
        walk=clearance_grid(grid,np.zeros(grid.shape,bool),resolution,self.engine.radius+resolution*.71)
        start_time=time.monotonic()
        for index,(a,b) in enumerate(zip(points,points[1:]),1):
            xy=[];reason=''
            if time.monotonic()-start_time>12:reason='本次规划时间达到上限，该段尚未完成检查'
            elif not self.engine.safe([a['x'],a['y']]):reason='起点位于未知区、障碍内或间隙不足'
            elif not self.engine.safe([b['x'],b['y']]):reason='目标位于未知区、障碍内或间隙不足'
            else:
                path,reason=plan(walk,self.engine.cell([a['x'],a['y']]),self.engine.cell([b['x'],b['y']]))
                if path:xy=[[a['x'],a['y']]]+[self.engine.point(p) for p in path[1:]]+[[b['x'],b['y']]]
                else:reason='没有连通的可通行路径'
            self.segments.append({'from':index,'to':index+1,'xy':xy,'valid':bool(xy),'reason':reason})
        self.set_goal();self.engine.command('run',{})

    def set_goal(self):
        p=self.points[self.index];self.engine.command('goal',{k:p[k] for k in ['x','y','yaw']})

    def tick(self,dt):
        if self.completed:return
        self.engine.tick(dt)
        if self.engine.state=='ARRIVED':
            self.reached.append(self.index+1)
            if self.index==len(self.points)-1:self.completed=True
            else:self.index+=1;self.set_goal();self.engine.command('run',{})

    def command(self,action):
        if action=='pause':self.engine.command('pause',{});self.engine.reason='路线模拟已暂停'
        elif action=='resume':
            if self.completed:raise ValueError('模拟已完成，请重新模拟路线')
            self.engine.command('run',{})
        elif action in ['ahead_obstacle','crossing_person','clear_obstacles']:
            if self.completed:raise ValueError('模拟已完成，请重新模拟路线')
            self.engine.command(action,{})
        else:raise ValueError('未知模拟操作')

    def snapshot(self):
        result=self.engine.snapshot()
        if self.completed:result.update(state='COMPLETED',reason='整条路线模拟完成，各站位置与朝向均通过模拟判定')
        result.update(route=self.name,map=self.map_key,point_ids=[p['id'] for p in self.points],
            target_index=self.index+1,total=len(self.points),reached=list(self.reached),segments=self.segments,
            planning_failures=[f"第{s['from']}→{s['to']}段：{s['reason']}" for s in self.segments if not s['valid']],
            start_reference='路线第一站；与真实机器人当前位置无关',signature=self.signature)
        return copy.deepcopy(result)
