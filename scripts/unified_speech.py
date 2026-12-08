"""Opt-in single-renderer speech path, gated by unified_speech_policy.json."""
import base64,hashlib,json,pathlib,queue,re,threading,time,uuid,wave
from urllib.parse import parse_qsl,urlsplit,urlunsplit,urlencode

def model_url(url,model):
    p=urlsplit(url);query=dict(parse_qsl(p.query));query['model']=model
    return urlunsplit((p.scheme,p.netloc,p.path,urlencode(query),p.fragment))

def send(socket,kind,**fields):
    socket.send(json.dumps({'event_id':uuid.uuid4().hex,'type':kind,**fields},ensure_ascii=False))

def receive(socket,key=''):
    value=socket.recv()
    if not value:raise RuntimeError('Cloud socket closed before completion')
    event=json.loads(value)
    if event.get('type')=='error':
        e=event.get('error') or {};msg=str(e.get('message',''))
        if key:msg=msg.replace(key,'[redacted]')
        raise RuntimeError(str(e.get('code',''))+' '+msg)
    return event

def wait(socket,kind,key):
    end=time.monotonic()+15
    while time.monotonic()<end:
        e=receive(socket,key)
        if e.get('type')==kind:return e
    raise RuntimeError('Timed out waiting for '+kind)

def normalize(text):
    # Keep the displayed name in pinyin; only the renderer sees Mandarin phonetics.
    text=re.sub(r'\bXiaoke\b','小科',text,flags=re.I)
    text=re.sub(r'\bSyensqo\b','Science Co',text,flags=re.I)
    return text

class Clauses:
    """Stream complete clauses without holding the full answer or splitting names."""
    def __init__(self):self.pending=''
    def feed(self,text,final=False):
        self.pending+=text;chunks=[]
        while self.pending:
            boundaries=list(re.finditer(r'[.!?;](?:\s|$)|,\s',self.pending))
            cut=next((m.end() for m in boundaries if m.end()>=24),None)
            if cut is None and len(self.pending)>=100:
                space=self.pending.rfind(' ',0,100)
                if space>=24:cut=space+1
            if cut is None:break
            chunks.append(self.pending[:cut].strip());self.pending=self.pending[cut:]
        if final and self.pending.strip():chunks.append(self.pending.strip());self.pending=''
        return chunks

class StreamingRenderer:
    """Preconnected TTS, streamed audio and bounded completion; no local playback."""
    def __init__(self,url,key,model='qwen3-tts-flash-realtime',voice='Ethan',on_audio=None,language_type='Auto'):
        self.url,self.key,self.model,self.voice=url,key,model,voice
        self.socket=None;self.thread=None;self.done=threading.Event();self.frames=[]
        self.first_audio=None;self.first_text_sent=None;self.error=None;self.ready_sec=None
        self.on_audio=on_audio;self.language_type=language_type
    def __enter__(self):
        import websocket
        started=time.monotonic()
        try:
            self.socket=websocket.create_connection(model_url(self.url,self.model),header=['Authorization: Bearer '+self.key],timeout=12,enable_multithread=True)
            wait(self.socket,'session.created',self.key)
            send(self.socket,'session.update',session={'voice':self.voice,'mode':'commit','language_type':self.language_type,'response_format':'pcm','sample_rate':24000,'speech_rate':1.0})
            wait(self.socket,'session.updated',self.key)
            self.ready_sec=time.monotonic()-started
            self.thread=threading.Thread(target=self.read,daemon=True);self.thread.start()
            return self
        except Exception:
            self.close();raise
    def read(self):
        from websocket import WebSocketTimeoutException
        try:
            while True:
                try:e=receive(self.socket,self.key)
                except WebSocketTimeoutException:continue
                kind=e.get('type')
                if kind=='response.audio.delta':
                    pcm=base64.b64decode(e['delta'],validate=True)
                    if pcm:
                        if self.first_audio is None:self.first_audio=time.monotonic()
                        self.frames.append(pcm)
                        if self.on_audio:self.on_audio(pcm)
                elif kind=='response.done' and e.get('response',{}).get('status') not in (None,'completed'):
                    raise RuntimeError('Speech synthesis did not complete')
                elif kind=='session.finished':break
        except Exception as e:
            self.error=str(e).replace(self.key,'[redacted]')
        finally:self.done.set()
    def append(self,text):
        if self.error:raise RuntimeError(self.error)
        if not text.strip():return
        if self.first_text_sent is None:self.first_text_sent=time.monotonic()
        send(self.socket,'input_text_buffer.append',text=normalize(text))
        send(self.socket,'input_text_buffer.commit')
    def finish(self,timeout=12):
        send(self.socket,'session.finish')
        if not self.done.wait(timeout):raise RuntimeError('TTS completion timeout')
        if self.error:raise RuntimeError(self.error)
        if not self.frames:raise RuntimeError('TTS returned no audio')
    def close(self):
        if self.socket:
            self.socket.close(timeout=1);self.socket=None
        if self.thread and self.thread.is_alive():self.thread.join(timeout=2)
    def __exit__(self,*args):self.close();return False

def save_wave(path,frames):
    with wave.open(str(path),'wb') as out:
        out.setnchannels(1);out.setsampwidth(2);out.setframerate(24000);out.writeframes(b''.join(frames))

def load_policy(root=None):
    root=pathlib.Path(root) if root else pathlib.Path(__file__).resolve().parents[1]
    path=root/'data/web_console/unified_speech_policy.json'
    if not path.exists():return None
    policy=json.loads(path.read_text())
    if policy.get('enabled') is not True:return None
    if policy.get('model')!='qwen3-tts-flash-realtime' or policy.get('voice')!='Ethan':
        raise RuntimeError('Unified speech policy differs from the verified trial')
    return {**policy,'root':str(root)}

def uniform_pcm(pcm):
    import numpy as np
    a=np.frombuffer(pcm,dtype='<i2').astype(np.float32)/32768.
    return (np.clip(np.tanh(a*2.6)*.96,-1,1)*32767).astype('<i2').tobytes()

def language_for_text(text):
    return 'Auto' if '小科' in normalize(text) else 'English'

def cache_path(text,policy):
    key=json.dumps({'model':policy['model'],'voice':policy['voice'],'language':language_for_text(text),'pcm':'uniform_2.6_v1','text':normalize(text)},sort_keys=True,ensure_ascii=False)
    digest=hashlib.sha256(key.encode()).hexdigest()
    return pathlib.Path(policy['root'])/'data/tts_cache/unified_v1'/(digest+'.wav')

def synthesize_cached(text,key,url,policy):
    path=cache_path(text,policy)
    if path.exists():return path
    path.parent.mkdir(parents=True,exist_ok=True)
    with StreamingRenderer(url,key,policy['model'],policy['voice'],language_type=language_for_text(text)) as renderer:
        renderer.append(text);renderer.finish(timeout=45)
        temporary=path.with_name(path.name+'.'+uuid.uuid4().hex+'.tmp')
        try:
            save_wave(temporary,[uniform_pcm(p) for p in renderer.frames]);temporary.replace(path)
        finally:temporary.unlink(missing_ok=True)
    return path

class LiveSpeech:
    """Prewarm independently of the answer socket; callbacks feed the existing player."""
    def __init__(self,url,key,policy,on_audio,errors,renderer_factory=StreamingRenderer):
        self.url,self.key,self.policy=url,key,policy;self.on_audio,self.errors=on_audio,errors
        self.renderer_factory=renderer_factory;self.renderer=None;self.cancel=threading.Event()
        self.finished=threading.Event();self.commands=queue.Queue(maxsize=64);self.started=None;self.first_audio=None
        self.thread=threading.Thread(target=self.work,daemon=True);self.thread.start()
    def work(self):
        try:
            with self.renderer_factory(self.url,self.key,self.policy['model'],self.policy['voice'],on_audio=self.audio) as renderer:
                self.renderer=renderer
                while not self.cancel.is_set():
                    try:text=self.commands.get(timeout=.1)
                    except queue.Empty:continue
                    if text is None:
                        renderer.finish();break
                    if self.started is None:self.started=time.monotonic()
                    renderer.append(text)
        except Exception as e:
            if not self.cancel.is_set():self.errors.put(RuntimeError('Unified speech failed: '+str(e).replace(self.key,'[redacted]')))
        finally:self.finished.set()
    def audio(self,pcm):
        if self.cancel.is_set():return
        if self.first_audio is None:self.first_audio=time.monotonic()
        self.on_audio(uniform_pcm(pcm))
    def feed(self,text):
        try:self.commands.put_nowait(text)
        except queue.Full:raise RuntimeError('Unified speech text backlog; aborting this turn')
    def finish(self,timeout=15):
        self.feed(None)
        if not self.finished.wait(timeout):raise RuntimeError('Unified speech completion timed out')
        if not self.errors.empty():raise self.errors.get_nowait()
        if self.first_audio is None:raise RuntimeError('Unified speech returned no audio')
    def close(self):
        self.cancel.set()
        if self.renderer:self.renderer.close()
        if self.thread.is_alive():self.thread.join(timeout=2)

INSTRUCTIONS=('You are 小科, a tour guide robot at the Syensqo exhibition. Always speak English only. '
              'Use one concise sentence, a steady warm male voice and a neutral American English accent. '
              'The proper name 小科 must be spoken in Mandarin. Say Syensqo as Science Co. Do not use tools or Markdown.')

def benchmark_answer(config,question,out,cascade=False,tts_model='qwen3-tts-flash-realtime'):
    import contextlib,websocket
    key=config['dashscope_api_key'];url=config['dashscope_ws_url'];model=config['dashscope_model']
    modes=['text'] if cascade else ['text','audio'];frames=[];text=[];first_audio=None;first_text=None;chunks=Clauses()
    with contextlib.ExitStack() as resources:
        renderer=resources.enter_context(StreamingRenderer(url,key,tts_model)) if cascade else None
        setup=time.monotonic();socket=websocket.create_connection(model_url(url,model),header=['Authorization: Bearer '+key],timeout=15,enable_multithread=True)
        resources.callback(lambda:socket.close(timeout=1))
        wait(socket,'session.created',key)
        send(socket,'session.update',session={'modalities':modes,'turn_detection':None,'voice':'Ethan','instructions':INSTRUCTIONS})
        wait(socket,'session.updated',key);setup_sec=time.monotonic()-setup
        start=time.monotonic()
        send(socket,'conversation.item.create',item={'type':'message','role':'user','content':[{'type':'input_text','text':question}]})
        send(socket,'response.create')
        seen_types=set()
        while time.monotonic()-start<35:
            e=receive(socket,key);kind=e.get('type');seen_types.add(kind)
            if kind in ('response.text.delta','response.audio_transcript.delta','response.output_text.delta'):
                delta=e.get('delta','')
                if delta:
                    if first_text is None:first_text=time.monotonic()
                    text.append(delta)
                    if renderer:
                        for chunk in chunks.feed(delta):renderer.append(chunk)
            elif kind=='response.audio.delta':
                if first_audio is None:first_audio=time.monotonic()
                frames.append(base64.b64decode(e['delta'],validate=True))
            elif kind=='response.done':
                if e.get('response',{}).get('status')!='completed':raise RuntimeError('Answer generation failed')
                break
        else:raise RuntimeError('Answer timeout')
        if renderer:
            for chunk in chunks.feed('',final=True):renderer.append(chunk)
            renderer.finish();frames=renderer.frames;first_audio=renderer.first_audio
        if not frames or first_audio is None:raise RuntimeError('No answer audio; event types='+','.join(sorted(seen_types)))
        save_wave(out,frames)
        return {'mode':'unified_streaming_tts' if cascade else 'direct_omni','tts_model':tts_model if cascade else None,
                'question':question,'text':''.join(text),'first_text_sec':None if first_text is None else round(first_text-start,4),
                'first_audio_sec':round(first_audio-start,4),'audio_sec':round(sum(map(len,frames))/48000,3),
                'lm_setup_sec':round(setup_sec,3),'tts_setup_sec':round(renderer.ready_sec,3) if renderer else None,
                'tts_first_chunk_sec':round(renderer.first_audio-renderer.first_text_sent,4) if renderer else None,
                'audio_file':str(out),'playback':False}
