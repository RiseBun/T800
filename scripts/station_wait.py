"""Mission-scoped station waiting and one shared, token-checked Continue action."""
import json,os,pathlib,time,uuid

def paths(root):
    directory=pathlib.Path(root)/'data/operation/station_wait';directory.mkdir(parents=True,exist_ok=True)
    return directory/'current.json',directory

def atomic(path,value):
    temporary=path.with_name(path.name+'.'+uuid.uuid4().hex+'.tmp')
    temporary.write_text(json.dumps(value,ensure_ascii=False));temporary.replace(path)

def current(root,mission_id=None):
    file,_=paths(root)
    try:value=json.loads(file.read_text())
    except (OSError,ValueError):return None
    if mission_id is not None and value.get('mission_id')!=mission_id:return None
    try:
        pid=int(value['pid'])
        if pid!=os.getpid():
            if os.name=='nt':return None  # signal 0 is not a portable process-liveness check.
            os.kill(pid,0)
    except (OSError,KeyError,ValueError):return None
    return value

class StationWait:
    def __init__(self,root,mission_id,index,point_id,kind):
        if kind not in ('pause','qa'):raise ValueError('Unknown station wait mode')
        self.root=root;self.file,self.directory=paths(root);self.token=uuid.uuid4().hex
        self.value={'token':self.token,'mission_id':mission_id,'index':index,'point_id':point_id,
                    'kind':kind,'pid':os.getpid(),'created':time.time()}
        self.resume=self.directory/(self.token+'.resume.json')
    def __enter__(self):atomic(self.file,self.value);return self
    def continued(self):return self.resume.exists()
    def __exit__(self,*args):
        try:
            if json.loads(self.file.read_text()).get('token')==self.token:self.file.unlink(missing_ok=True)
        except (OSError,ValueError):pass
        self.resume.unlink(missing_ok=True)
        return False

def request_continue(root,mission_id,token):
    value=current(root,mission_id)
    if not value or not token or value.get('token')!=token:raise ValueError('当前等待已变化，请刷新后点击继续')
    _,directory=paths(root)
    atomic(directory/(token+'.resume.json'),{'token':token,'at':time.time()})
    return {'message':'正在结束问答并继续导览' if value['kind']=='qa' else '已请求继续导览','kind':value['kind']}

def drain_feedback(spin_once,budget_sec=.012,max_callbacks=128,clock=time.monotonic):
    """Drain ready callbacks without waiting; a single callback per 50ms starves joint feedback."""
    end=clock()+budget_sec
    count=0
    while count<max_callbacks and clock()<end:
        spin_once();count+=1
    return count

def wait_paused(root,mission_id,index,point_id,cancel,pump,zero,progress,interval=.005):
    """No timeout release. Existing controller gates stay active while holding zero."""
    with StationWait(root,mission_id,index,point_id,'pause') as waiting:
        progress()
        while not cancel.is_set() and not waiting.continued():
            zero();pump();cancel.wait(interval)
        zero()
        return not cancel.is_set()
