"""Disk-robot navigation simulation. No ROS, sockets, or physical control imports."""
import math
import numpy as np
from scipy.ndimage import distance_transform_edt
from navigation_geometry import clearance_grid, plan


def angle(value):return math.atan2(math.sin(value),math.cos(value))


def demo_map():
    grid=np.zeros((160,240),dtype=np.int8)
    grid[:3,:]=100;grid[-3:,:]=100;grid[:,:3]=100;grid[:,-3:]=100
    grid[60:100,100:140]=100
    return grid,.05,np.array([0.,0.])


class Simulation:
    def __init__(self,grid,resolution,origin,name='演示场地',pose=None):
        self.grid=np.asarray(grid,dtype=np.int8);self.res=float(resolution);self.origin=np.array(origin[:2],float)
        self.name=name;self.radius=.45;self.speed=.6;self.turn_speed=1.2
        self.robot=None if pose is None else list(pose);self.goal=None;self.obstacles=[];self.path=[]
        self.elapsed=0.;self.running=False;self.state='IDLE';self.reason='设置模拟起点和目标，拖动确定朝向'
        self.plans=0;self.travel=0.;self.replan_at=-1.;self.next_id=1;self.revision=0
        self.walk=None;self.static_distance=distance_transform_edt(np.pad(self.grid==0,1,constant_values=False))[1:-1,1:-1]*self.res

    def cell(self,p):return tuple(np.floor((np.asarray(p[:2])-self.origin)/self.res).astype(int))
    def point(self,p):return (self.origin+(np.asarray(p)+.5)*self.res).tolist()

    def safe(self,p):
        x,y=self.cell(p);h,w=self.grid.shape
        if not 0<=x<w or not 0<=y<h or self.static_distance[y,x]<=self.radius:return False
        # Robot center may lie anywhere inside its grid cell. Cover that offset.
        margin=self.res*math.sqrt(2)/2
        if self.static_distance[y,x]<=self.radius+margin:return False
        return all(math.hypot(p[0]-o['x'],p[1]-o['y'])>self.radius+o['radius'] for o in self.obstacles)

    def obstacle_grid(self):
        blocked=np.zeros(self.grid.shape,bool)
        for obstacle in self.obstacles:
            x,y=self.cell([obstacle['x'],obstacle['y']]);n=math.ceil(obstacle['radius']/self.res)+1
            lx,hx=max(0,x-n),min(self.grid.shape[1],x+n+1);ly,hy=max(0,y-n),min(self.grid.shape[0],y+n+1)
            if lx>=hx or ly>=hy:continue
            yy,xx=np.mgrid[ly:hy,lx:hx]
            wx=self.origin[0]+(xx+.5)*self.res;wy=self.origin[1]+(yy+.5)*self.res
            blocked[ly:hy,lx:hx]|=(wx-obstacle['x'])**2+(wy-obstacle['y'])**2<=(obstacle['radius']+self.res*.71)**2
        return blocked

    def actor_position(self,obstacle,when):
        if obstacle.get('kind')=='crossing':
            fraction=np.clip((when-obstacle['started'])/obstacle['duration'],0.,1.)
            return np.asarray(obstacle['start'])+(np.asarray(obstacle['end'])-obstacle['start'])*fraction
        if obstacle.get('moving'):return np.array([obstacle['x'],obstacle['anchor_y']+1.4*math.sin(when*.65)])
        return np.array([obstacle['x'],obstacle['y']])

    def person_risk(self,velocity):
        # In this simulator the actor follows a known script, independent of the
        # robot. Check its short future path before admitting a robot step.
        for obstacle in self.obstacles:
            if not obstacle.get('moving'):continue
            for dt in np.linspace(0,1.3,27):
                actor=self.actor_position(obstacle,self.elapsed+dt)
                robot=np.asarray(self.robot[:2])+np.asarray(velocity)*dt
                if np.linalg.norm(actor-robot)<self.radius+obstacle['radius']+.15:return True
        return False

    def add_ahead(self,person=False):
        if not self.path:raise ValueError('当前没有可用路径，请先运行路线模拟')
        if len(self.obstacles)>=12:raise ValueError('模拟障碍已达12个，请先清除')
        radius=.25 if person else .3
        for index,p in enumerate(self.path):
            ahead=np.linalg.norm(np.asarray(p)-self.robot[:2])
            if ahead<1.05 or np.linalg.norm(np.asarray(p)-self.goal[:2])<.8:continue
            previous=self.path[max(0,index-3)] if index else self.robot[:2]
            direction=np.asarray(p)-previous;length=np.linalg.norm(direction)
            if length<1e-6:continue
            if person:
                side=np.array([-direction[1],direction[0]])/length
                start=np.asarray(p)-side;end=np.asarray(p)+side
                # Don't send the simulated person through walls or unknown cells.
                valid=True
                for fraction in np.linspace(0,1,45):
                    x,y=self.cell(start+(end-start)*fraction)
                    if not 0<=x<self.grid.shape[1] or not 0<=y<self.grid.shape[0] or self.static_distance[y,x]<=radius+self.res*.71:valid=False;break
                if not valid:continue
                actor={'id':self.next_id,'x':float(start[0]),'y':float(start[1]),'radius':radius,'moving':True,'kind':'crossing',
                    'start':start.tolist(),'end':end.tolist(),'started':self.elapsed+max(0.,(ahead-1.1)/self.speed),'duration':4.}
            else:actor={'id':self.next_id,'x':float(p[0]),'y':float(p[1]),'anchor_y':float(p[1]),'radius':radius,'moving':False}
            if np.linalg.norm(np.asarray([actor['x'],actor['y']])-self.robot[:2])<=self.radius+radius+.1:continue
            if any(np.linalg.norm(np.asarray([actor['x'],actor['y']])-[o['x'],o['y']])<=radius+o['radius']+.1 for o in self.obstacles):continue
            self.obstacles.append(actor);self.next_id+=1;self.replan();return
        raise ValueError('当前路段太短或没有合适空间，请在更长、开阔的路段测试')

    def replan(self):
        self.path=[];self.plans+=1;self.replan_at=self.elapsed
        if self.robot is None or self.goal is None:self.state='IDLE';self.reason='请先设置起点和目标';return
        if not self.safe(self.robot):self.state='BLOCKED';self.reason='模拟机器人当前位置的间隙不足，请移开障碍或重设起点';return
        if not self.safe(self.goal):self.state='BLOCKED';self.reason='目标位于障碍、未知区或间隙不足的位置';return
        self.walk=clearance_grid(self.grid,self.obstacle_grid(),self.res,self.radius+self.res*.71)
        route,reason=plan(self.walk,self.cell(self.robot),self.cell(self.goal))
        if not route:self.state='BLOCKED';self.reason='没有可通行路径，模拟机器人停下等待';return
        self.path=[self.point(p) for p in route[1:]]
        # Retain true endpoint and heading; don't silently snap to another goal.
        self.path.append(self.goal[:2]);self.state='MOVING' if self.running else 'READY'
        self.reason='已规划；新增障碍后会重新计算，无法通行则停车'

    def command(self,action,payload):
        self.revision+=1
        def pose():
            p=[float(payload[k]) for k in ['x','y','yaw']]
            if not np.isfinite(p).all():raise ValueError('位置或朝向无效')
            p[2]=angle(p[2]);return p
        if action=='start_pose':self.running=False;self.robot=pose();self.travel=0.;self.state='IDLE';self.replan()
        elif action=='goal':self.goal=pose();self.replan()
        elif action=='run':
            if self.robot is None or self.goal is None:raise ValueError('请先设置模拟起点和目标')
            self.running=True;self.replan()
        elif action=='pause':self.running=False;self.state='PAUSED';self.reason='模拟已暂停，障碍也暂停'
        elif action=='add_obstacle':
            p=pose();radius=float(payload.get('radius',.35))
            if not .1<=radius<=1.5:raise ValueError('障碍半径超出范围')
            moving=bool(payload.get('moving',False))
            if self.robot is not None and math.hypot(p[0]-self.robot[0],p[1]-self.robot[1])<=self.radius+radius+.05:raise ValueError('请把障碍放在模拟机器人之外')
            self.obstacles.append({'id':self.next_id,'x':p[0],'y':p[1],'anchor_y':p[1],'radius':radius,'moving':moving})
            self.next_id+=1;self.replan()
        elif action=='clear_obstacles':self.obstacles=[];self.replan()
        elif action=='ahead_obstacle':self.add_ahead()
        elif action=='crossing_person':self.add_ahead(person=True)
        elif action=='block_path':
            if not self.path:raise ValueError('先规划一条路径，再加入路障')
            target=next((p for p in self.path if math.hypot(p[0]-self.robot[0],p[1]-self.robot[1])>=1.8),None)
            if target is None:raise ValueError('剩余路径太短，请选远一些的目标')
            self.obstacles.append({'id':self.next_id,'x':target[0],'y':target[1],'anchor_y':target[1],'radius':.45,'moving':False})
            self.next_id+=1;self.replan()
        else:raise ValueError('未知模拟操作')

    def tick(self,dt):
        if not self.running:return
        dt=max(0.,min(float(dt),.2));self.elapsed+=dt
        for obstacle in self.obstacles:
            if obstacle['moving']:
                position=self.actor_position(obstacle,self.elapsed);obstacle['x'],obstacle['y']=map(float,position)
        self.obstacles=[o for o in self.obstacles if o.get('kind')!='crossing' or self.elapsed<=o['started']+o['duration']]
        if self.elapsed-self.replan_at>=.4:self.replan()
        if not self.safe(self.robot):self.state='BLOCKED';self.reason='障碍进入模拟机器人周围，停车等待';return
        if self.state=='BLOCKED' or not self.path:return
        distance=math.hypot(self.robot[0]-self.goal[0],self.robot[1]-self.goal[1])
        if distance<=.035:
            error=angle(self.goal[2]-self.robot[2]);self.robot[2]=angle(self.robot[2]+np.clip(error,-self.turn_speed*dt,self.turn_speed*dt))
            self.state='ALIGNING';self.reason='已到目标附近，正在对齐目标朝向'
            if abs(error)<=.025:self.running=False;self.state='ARRIVED';self.reason='模拟到达：位置与朝向均达标'
            return
        # Follow adjacent A* cells without shortcuts across corners. Interpolate
        # robot sweeps and test each sample against current simulated obstacles.
        while len(self.path)>1 and math.hypot(self.path[0][0]-self.robot[0],self.path[0][1]-self.robot[1])<.025:self.path.pop(0)
        target=self.path[0];dx,dy=target[0]-self.robot[0],target[1]-self.robot[1];length=math.hypot(dx,dy)
        error=angle(math.atan2(dy,dx)-self.robot[2])
        velocity=np.array([dx,dy])/max(length,1e-9)*self.speed if abs(error)<=.15 else np.zeros(2)
        if self.person_risk(velocity):self.state='YIELDING';self.reason='模拟行人即将进入近身通道，停车让行';return
        self.robot[2]=angle(self.robot[2]+np.clip(error,-self.turn_speed*dt,self.turn_speed*dt))
        if abs(error)>.15:return
        step=min(self.speed*dt,length)
        if length<1e-9:return
        before=np.array(self.robot[:2]);after=before+np.array([dx,dy])/length*step
        for fraction in np.linspace(0,1,max(2,math.ceil(step/(self.res*.4))+1)):
            if not self.safe(before+(after-before)*fraction):
                self.state='BLOCKED';self.reason='当前通道被新障碍占用，停车并等待重新规划';self.replan_at=-1.;return
        self.robot[:2]=after.tolist();self.travel+=step;self.state='MOVING'

    def snapshot(self):
        distance=None if self.robot is None or self.goal is None else math.hypot(self.robot[0]-self.goal[0],self.robot[1]-self.goal[1])
        yaw=None if distance is None else abs(angle(self.robot[2]-self.goal[2]))
        return {'name':self.name,'robot':self.robot,'goal':self.goal,'path':self.path,'obstacles':self.obstacles,
                'state':self.state,'reason':self.reason,'running':self.running,'elapsed':self.elapsed,'plans':self.plans,
                'distance':distance,'yaw_error':yaw,'travel':self.travel,'radius':self.radius,'speed':self.speed,
                'revision':self.revision,'simulation_only':True,'motion_commands':False}
