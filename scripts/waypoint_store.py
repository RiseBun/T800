"""Map-bound teaching storage with locked, atomic writes and explicit draft poses."""
import copy,json,math,os,tempfile,threading
try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX local testing
    fcntl=None
from contextlib import contextmanager
from datetime import datetime,timezone
from pathlib import Path
import yaml

_FALLBACK_LOCK=threading.RLock()


class WaypointStore:
    def __init__(self,directory):
        self.directory=Path(directory)
        self.bundle=json.loads((self.directory/'map_bundle.json').read_text(encoding='utf-8'))

    @contextmanager
    def locked(self):
        if fcntl is None:
            with _FALLBACK_LOCK:
                yield
            return
        with (self.directory/'teaching.lock').open('a',encoding='utf-8') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            yield

    def read(self,kind):
        path=self.directory/(kind+'.yaml')
        data=yaml.safe_load(path.read_text()) if path.exists() else None
        if data is None:data={**{k:self.bundle[k] for k in ['map_id','map_version']},kind:[]}
        for key in ['map_id','map_version']:
            if data.get(key)!=self.bundle[key]:raise ValueError('Point/route map version mismatch')
        if kind=='points':
            if data.get('frame_id',self.bundle['frame_id'])!=self.bundle['frame_id']:raise ValueError('Point frame mismatch')
            data['frame_id']=self.bundle['frame_id']
        if not isinstance(data.get(kind),list):raise ValueError('Invalid teaching file')
        canonical=self.directory/'teaching.json'
        if canonical.exists():
            database=json.loads(canonical.read_text())
            if database.get('schema')!=1 or any(database.get(k)!=self.bundle[k] for k in ['map_id','map_version']):raise ValueError('Teaching database map version mismatch')
            data=copy.deepcopy(database[kind])
        return data

    def atomic(self,path,content):
        fd,name=tempfile.mkstemp(prefix='.'+path.stem+'-',dir=self.directory)
        try:
            with os.fdopen(fd,'w',encoding='utf-8') as stream:
                stream.write(content)
                stream.flush();os.fsync(stream.fileno())
            os.replace(name,path)
            if hasattr(os,'O_DIRECTORY'):
                directory_fd=os.open(self.directory,os.O_RDONLY|os.O_DIRECTORY)
                try:os.fsync(directory_fd)
                finally:os.close(directory_fd)
        finally:
            if os.path.exists(name):os.unlink(name)

    def commit(self,points,routes):
        # One authoritative atomic commit binds a new point and its route stop.
        database={'schema':1,**{k:self.bundle[k] for k in ['map_id','map_version']},'points':points,'routes':routes}
        self.atomic(self.directory/'teaching.json',json.dumps(database,ensure_ascii=False,allow_nan=False,indent=2))
        # YAML remains a compatibility/export view; readers use the canonical DB.
        for kind,data in [('points',points),('routes',routes)]:
            try:self.atomic(self.directory/(kind+'.yaml'),yaml.safe_dump(data,allow_unicode=True,sort_keys=False))
            except OSError:pass

    def write(self,kind,data):
        self.commit(data if kind=='points' else self.read('points'),data if kind=='routes' else self.read('routes'))

    def record(self,candidate,name='',draft=False,point_id=None,position_tolerance=.20,yaw_tolerance_deg=10.):
        if not draft:raise ValueError('Body calibration/time validation incomplete; only explicit --draft capture is available')
        if not candidate.get('capture_ready'):raise ValueError(candidate.get('reason','Robot is not stable or localization is invalid'))
        for key in ['map_id','map_version']:
            if candidate.get(key)!=self.bundle[key]:raise ValueError('Capture map mismatch')
        if candidate.get('pose_reference')!='LINK_BASE':raise ValueError('Record body pose, never sensor pose')
        values=[float(candidate[k]) for k in ['x','y','yaw']]
        if not all(math.isfinite(v) for v in values):raise ValueError('Non-finite captured pose')
        if not .03<=position_tolerance<=1 or not 1<=yaw_tolerance_deg<=45:raise ValueError('Invalid arrival tolerances')
        with self.locked():
            data=self.read('points')
            point=self.insert_point(data,candidate,name,point_id,position_tolerance,yaw_tolerance_deg)
            self.write('points',data)
        return point

    def insert_point(self,data,candidate,name,point_id,position_tolerance,yaw_tolerance_deg):
        values=[float(candidate[k]) for k in ['x','y','yaw']];points=data['points']
        if point_id is None:
            point_id=max(data.get('next_point_id',1),max([p['id'] for p in points],default=0)+1)
            data['next_point_id']=point_id+1
        elif not any(p['id']==point_id for p in points):raise ValueError('Point ID does not exist')
        previous=next((p for p in points if p['id']==point_id),{})
        point={'id':point_id,'name':name or previous.get('name') or f'点位{point_id}',
            'x':values[0],'y':values[1],'yaw':math.atan2(math.sin(values[2]),math.cos(values[2])),
            'position_tolerance_m':position_tolerance,'yaw_tolerance_rad':math.radians(yaw_tolerance_deg),
            'hold_sec':1.5,'status':'draft','pose_reference':'LINK_BASE','executable':False,
            'speech_text':previous.get('speech_text',''),'enroute_speech_text':previous.get('enroute_speech_text',''),'gesture':previous.get('gesture',''),
            'qa_enabled':bool(previous.get('qa_enabled',False)),
            'pause_after_speech':bool(previous.get('pause_after_speech',False)),
            'qa_start_prompt':previous.get('qa_start_prompt',''),
            'qa_end_prompt':previous.get('qa_end_prompt',''),
            'captured_at_utc':datetime.now(timezone.utc).isoformat(),
            'capture_evidence':copy.deepcopy(candidate)}
        data['points']=[p if p['id']!=point_id else point for p in points]
        if not previous:data['points'].append(point)
        return point

    def update_presentation(self,point_id,speech_text=None,gesture=None,name=None,enroute_speech_text=None,qa_enabled=None,qa_start_prompt=None,qa_end_prompt=None,pause_after_speech=None):
        with self.locked():
            data=self.read('points')
            point=next((p for p in data['points'] if p['id']==point_id),None)
            if point is None:raise ValueError('Point ID does not exist')
            if name is not None:
                cleaned=str(name).strip()[:100]
                if cleaned:point['name']=cleaned
            if speech_text is not None:
                point['speech_text']=str(speech_text).strip()[:1000]
            if enroute_speech_text is not None:
                point['enroute_speech_text']=str(enroute_speech_text).strip()[:1000]
            if gesture is not None:
                point['gesture']=str(gesture).strip()[:64]
            if qa_enabled is True and pause_after_speech is True:raise ValueError('现场问答与普通暂停只能选择一种')
            if pause_after_speech is not None:
                if not isinstance(pause_after_speech,bool):raise ValueError('暂停开关必须是布尔值')
                point['pause_after_speech']=pause_after_speech
                if pause_after_speech:point['qa_enabled']=False
            if qa_enabled is not None:
                point['qa_enabled']=bool(qa_enabled)
                if qa_enabled:point['pause_after_speech']=False
            if qa_start_prompt is not None:
                point['qa_start_prompt']=str(qa_start_prompt).strip()[:500]
            if qa_end_prompt is not None:
                point['qa_end_prompt']=str(qa_end_prompt).strip()[:500]
            self.write('points',data)
        return copy.deepcopy(point)

    def create_route(self,name):
        name=name.strip()
        if not name or len(name)>100:raise ValueError('Route name is required')
        with self.locked():
            data=self.read('routes')
            if any(r['name']==name for r in data['routes']):raise ValueError('Route name already exists')
            route={'name':name,'point_ids':[],'status':'recording'};data['routes'].append(route);self.write('routes',data)
        return route

    def capture_route(self,name,candidate,point_name='',position_tolerance=.20,yaw_tolerance_deg=10.):
        # Same validation as standalone capture, without a separate point write.
        if not candidate.get('capture_ready'):raise ValueError(candidate.get('reason','Capture not ready'))
        if any(candidate.get(k)!=self.bundle[k] for k in ['map_id','map_version']):raise ValueError('Capture map mismatch')
        if candidate.get('pose_reference')!='LINK_BASE':raise ValueError('Record body pose, never sensor pose')
        if not all(math.isfinite(float(candidate[k])) for k in ['x','y','yaw']):raise ValueError('Non-finite captured pose')
        if not .03<=position_tolerance<=1 or not 1<=yaw_tolerance_deg<=45:raise ValueError('Invalid arrival tolerances')
        with self.locked():
            points=self.read('points');routes=self.read('routes')
            route=next((r for r in routes['routes'] if r['name']==name),None)
            if route is None:raise ValueError('Create or select a route first')
            if route.get('status')!='recording':raise ValueError('Resume route recording before capturing another stop')
            point=self.insert_point(points,candidate,point_name or f"第{len(route['point_ids'])+1}站",None,position_tolerance,yaw_tolerance_deg)
            route['point_ids'].append(point['id']);self.commit(points,routes)
        return {'route':route,'point':point,'stop_index':len(route['point_ids'])}

    def finish_route(self,name,ids=None):
        with self.locked():
            routes=self.read('routes');known={p['id'] for p in self.read('points')['points']}
            route=next((r for r in routes['routes'] if r['name']==name),None)
            if route is None:raise ValueError('Unknown route name')
            selected=route['point_ids'] if ids is None else list(ids)
            if not selected or any(i not in known for i in selected):raise ValueError('Route needs existing stops before saving')
            route.update(point_ids=selected,status='saved');self.write('routes',routes)
        return route

    def resume_route(self,name):
        with self.locked():
            data=self.read('routes');route=next((r for r in data['routes'] if r['name']==name),None)
            if route is None:raise ValueError('Unknown route name')
            route['status']='recording';self.write('routes',data)
        return route

    def route(self,name,ids):
        if not name.strip() or len(name)>100 or not ids:raise ValueError('Route needs a name and ordered points')
        with self.locked():
            points=self.read('points')['points'];known={p['id'] for p in points}
            if any(i not in known for i in ids):raise ValueError('Route references an unknown point')
            data=self.read('routes')
            route={'name':name,'point_ids':list(ids)}
            data['routes']=[r for r in data['routes'] if r['name']!=name]+[route]
            self.write('routes',data)
        return route

    def delete(self,point_id):
        with self.locked():
            routes=self.read('routes')['routes']
            if any(point_id in r['point_ids'] for r in routes):raise ValueError('Point is used by a route; update route first')
            data=self.read('points')
            if not any(p['id']==point_id for p in data['points']):raise ValueError('Point ID does not exist')
            data['points']=[p for p in data['points'] if p['id']!=point_id];self.write('points',data)

    def resolve_route(self,name):
        with self.locked():
            routes=self.read('routes')['routes'];points={p['id']:p for p in self.read('points')['points']}
            route=next((r for r in routes if r['name']==name),None)
            if route is None:raise ValueError('Unknown route name')
            if any(i not in points for i in route['point_ids']):raise ValueError('Route contains missing points')
            return [copy.deepcopy(points[i]) for i in route['point_ids']]
