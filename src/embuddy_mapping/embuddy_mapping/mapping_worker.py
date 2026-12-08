"""Own point processing in a spawned process, isolated from ROS odometry reception."""
import multiprocessing as mp
from pathlib import Path
import queue
import time
import traceback

from .voxel_store import VoxelStore


def work(incoming, outgoing, directory, config):
    try:
        store = VoxelStore(Path(directory) / 'voxel_tiles', config['voxel_size'],
                           config['cache_mb'], config['preview_points'])
        sent = previewed = 0.
        def report(final=False):
            nonlocal sent, previewed
            now = time.monotonic()
            if final or now-sent >= .5:
                item = dict(store.status(), final=final)
                if final or now-previewed >= 2:
                    item['preview'] = store.preview()
                    previewed = now
                try:
                    outgoing.put_nowait(item)
                except queue.Full:
                    if final:
                        outgoing.put(item, timeout=10)
                sent = now
        report()
        while True:
            try:
                message = incoming.get(timeout=.2)
            except queue.Empty:
                report()
                continue
            if message[0] == 'cloud':
                store.add(message[1], message[2])
            elif message[0] == 'checkpoint':
                store.checkpoint()
            elif message[0] == 'finish':
                store.export(Path(directory) / 'map.pcd')
                report(True)
                return
            report()
    except BaseException:
        outgoing.put({'error': traceback.format_exc()}, timeout=10)


class MappingWorker:
    def __init__(self, directory, config):
        context = mp.get_context('spawn')
        self.incoming = context.Queue(maxsize=16)
        self.outgoing = context.Queue(maxsize=8)
        self.process = context.Process(target=work, args=(self.incoming, self.outgoing, str(directory), config))
        self.process.start()
        self.latest = {'frames': 0, 'voxels': 0, 'capacity_drops': 0, 'tiles': 0}
        self.preview = None
        self.finished = False
        self.accepted = 0

    def poll(self):
        while True:
            try:
                item = self.outgoing.get_nowait()
            except queue.Empty:
                break
            if 'preview' in item:
                self.preview = item.pop('preview')
            self.latest.update(item)
            self.finished |= bool(item.get('final'))
        if not self.process.is_alive() and not self.finished and 'error' not in self.latest:
            # A normally exiting process may still be flushing its final queue item.
            if self.process.exitcode not in (None, 0):
                self.latest['error'] = f'Mapping worker exited {self.process.exitcode}'
        return self.latest

    def add(self, xyz, rgb):
        self.poll()
        if self.finished or 'error' in self.latest or not self.process.is_alive():
            raise RuntimeError(self.latest.get('error', 'Mapping worker is not running'))
        try:
            self.incoming.put_nowait(('cloud', xyz, rgb))
        except queue.Full:
            raise RuntimeError('Mapping processing backlog reached 16 frames; capture stopped, raw bag retained')
        self.accepted += 1

    def checkpoint(self):
        if self.finished:
            return True
        try:
            self.incoming.put_nowait(('checkpoint',))
            return True
        except queue.Full:
            return False

    def finish(self, timeout=90):
        self.poll()
        if self.finished:
            return self.latest
        if not self.process.is_alive():
            self.poll()
            raise RuntimeError(self.latest.get('error', 'Worker exited before final map was saved'))
        deadline = time.monotonic() + timeout
        self.incoming.put(('finish',), timeout=10)
        while time.monotonic() < deadline:
            self.poll()
            if 'error' in self.latest:
                raise RuntimeError(self.latest['error'])
            if self.finished:
                self.process.join(timeout=5)
                return self.latest
            time.sleep(.02)
        raise TimeoutError('Mapping final save timed out; raw bag and tile checkpoints retained')

    def close(self):
        try:
            if not self.finished:
                self.finish()
        finally:
            if self.process.is_alive():
                self.process.terminate()
                self.process.join(timeout=5)
            if not self.finished:
                # A failed consumer cannot drain the parent's IPC feeder.
                self.incoming.cancel_join_thread()
            self.incoming.close()
            self.outgoing.close()
