"""Wait for recorder initialization before its single graceful stop signal."""
import os,signal,subprocess,time
from pathlib import Path


class RecorderFinalizer:
    def __init__(self,process,directory,startup_timeout=8.):
        self.process=process;self.directory=Path(directory);self.startup_deadline=time.monotonic()+startup_timeout
        self.signaled=False;self.opened=False;self.outcome='STARTING';self.error=''

    def ready(self):
        self.opened=self.opened or any((self.directory/'raw_bag').glob('*.mcap'))
        return self.opened and self.process.poll() is None

    def finish(self,timeout=15.):
        # SIGINT during the Python CLI import phase cannot finalize a ROS bag.
        while self.process.poll() is None and not self.ready() and time.monotonic()<self.startup_deadline:time.sleep(.05)
        if self.process.poll() is None and not self.signaled:
            try:os.killpg(self.process.pid,signal.SIGINT);self.signaled=True
            except ProcessLookupError:pass
        try:self.process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            self.outcome='STOPPING';self.error='Recorder shutdown pending; check recorder.log';return False
        if (self.directory/'raw_bag/metadata.yaml').is_file():self.outcome='FINALIZED';self.error='';return True
        if not self.opened and not any((self.directory/'raw_bag').glob('*.mcap')):
            self.outcome='NOT_STARTED';self.error='Recorder did not open storage; no raw capture was created';return True
        self.outcome='INCOMPLETE';self.error='Recorder metadata not finalized; check recorder.log';return False
