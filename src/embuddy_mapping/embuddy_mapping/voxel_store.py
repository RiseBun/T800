"""Disk-backed sparse voxel tiles. No ROS imports; used live and for bag recovery."""
from collections import OrderedDict
import json
import math
import os
from pathlib import Path
import time

import numpy as np


RECORD = np.dtype([('cell', '<u4'), ('point', '<f4', (4,))])


def write_pcd(path, count, blocks):
    path = Path(path)
    temp = path.with_suffix(path.suffix + '.tmp')
    written = 0
    with temp.open('wb') as stream:
        stream.write(('# Embuddy Odin2 odometry map; no loop closure\nVERSION 0.7\n'
                      'FIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
                      f'WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                      f'POINTS {count}\nDATA binary\n').encode())
        for block in blocks:
            stream.write(np.ascontiguousarray(block, dtype='<f4').tobytes())
            written += len(block)
        if written != count:
            raise ValueError(f'PCD count mismatch: {written} != {count}')
        stream.flush()
        os.fsync(stream.fileno())
    temp.replace(path)


class VoxelStore:
    """First point per 4cm cell, with bounded LRU memory and atomic tile files.

    A tile covers 100 cells per axis. Global integer voxel coordinates are used
    before splitting into tiles, including at negative-coordinate boundaries.
    Dirty tile writes happen only in the mapping worker, never a ROS callback.
    """
    def __init__(self, directory, voxel_size=.04, cache_mb=256, preview_points=60000):
        if not math.isfinite(voxel_size) or voxel_size <= 0 or cache_mb <= 0 or preview_points <= 0:
            raise ValueError('Invalid voxel store configuration')
        self.root = Path(directory)
        self.root.mkdir(parents=True, exist_ok=False)
        self.voxel_size = float(voxel_size)
        self.cache_budget = int(cache_mb * 1024**2)
        self.preview_limit = int(preview_points)
        self.cache = OrderedDict()
        self.dirty = set()
        self.index = {}
        self.samples = {}
        self.cache_bytes = self.count = self.frames = 0
        self.checkpoints = 0

    @staticmethod
    def name(key):
        return '_'.join(map(str, key)) + '.npy'

    def load(self, key):
        if key in self.cache:
            self.cache.move_to_end(key)
            return self.cache[key]
        data = np.load(self.root / self.name(key), allow_pickle=False) if key in self.index else np.empty(0, RECORD)
        self.cache[key] = data
        self.cache_bytes += data.nbytes
        return data

    def flush_tile(self, key):
        if key not in self.dirty:
            return
        path = self.root / self.name(key)
        temp = path.with_suffix('.tmp')
        with temp.open('wb') as stream:
            np.save(stream, self.cache[key], allow_pickle=False)
        temp.replace(path)
        self.dirty.remove(key)

    def evict(self):
        while self.cache_bytes > self.cache_budget and len(self.cache) > 1:
            key = next(iter(self.cache))
            self.flush_tile(key)
            self.cache_bytes -= self.cache.pop(key).nbytes

    def add(self, xyz, rgb):
        xyz = np.asarray(xyz, dtype=np.float32)
        rgb = np.asarray(rgb, dtype=np.uint32)
        if xyz.ndim != 2 or xyz.shape[1] != 3 or len(rgb) != len(xyz):
            raise ValueError('Invalid point/color layout')
        valid = np.isfinite(xyz).all(axis=1) & (np.abs(xyz) < 10000).all(axis=1)
        valid &= np.linalg.norm(xyz, axis=1) > .001
        xyz, rgb = xyz[valid], rgb[valid]
        if len(xyz):
            cells = np.floor(xyz.astype(np.float64) / self.voxel_size).astype(np.int64)
            tiles = cells // 100
            local = cells - tiles * 100
            ids = (local[:, 0] * 10000 + local[:, 1] * 100 + local[:, 2]).astype(np.uint32)
            order = np.lexsort((ids, tiles[:, 2], tiles[:, 1], tiles[:, 0]))
            tiles, ids = tiles[order], ids[order]
            boundaries = np.r_[0, np.flatnonzero(np.any(tiles[1:] != tiles[:-1], axis=1)) + 1, len(tiles)]
            for begin, end in zip(boundaries[:-1], boundaries[1:]):
                key = tuple(map(int, tiles[begin]))
                unique = np.r_[True, ids[begin+1:end] != ids[begin:end-1]]
                candidates = np.arange(begin, end)[unique]
                old = self.load(key)
                positions = np.searchsorted(old['cell'], ids[candidates])
                unseen = positions == len(old)
                inside = ~unseen
                unseen[inside] = old['cell'][positions[inside]] != ids[candidates[inside]]
                candidates = candidates[unseen]
                if len(candidates):
                    source = order[candidates]
                    added = np.empty(len(candidates), RECORD)
                    added['cell'] = ids[candidates]
                    added['point'][:, :3] = xyz[source]
                    added['point'][:, 3] = rgb[source].view('<f4')
                    # Both arrays are already sorted and disjoint. Linear merge
                    # avoids repeatedly sorting all old points as the tile grows.
                    merged = np.empty(len(old)+len(added), RECORD)
                    inserted = np.searchsorted(old['cell'],added['cell'])+np.arange(len(added))
                    original = np.ones(len(merged), dtype=bool)
                    original[inserted] = False
                    merged[inserted] = added
                    merged[original] = old
                    self.cache[key] = merged
                    self.cache_bytes += merged.nbytes - old.nbytes
                    self.index[key] = len(merged)
                    self.count += len(added)
                    self.dirty.add(key)
                    self.samples[key] = merged['point'][np.linspace(0, len(merged)-1, min(256, len(merged)), dtype=int)].copy()
                self.evict()
        self.frames += 1

    def preview(self):
        if not self.samples:
            return np.empty((0, 4), '<f4')
        # Every occupied tile contributes; the preview never dictates map storage.
        budget = max(1, self.preview_limit // len(self.samples))
        blocks = [a[np.linspace(0, len(a)-1, min(budget, len(a)), dtype=int)] for a in self.samples.values()]
        points = np.concatenate(blocks)
        if len(points) > self.preview_limit:
            points = points[np.linspace(0, len(points)-1, self.preview_limit, dtype=int)]
        return points

    def checkpoint(self):
        for key in list(self.dirty):
            self.flush_tile(key)
        document = {'format': 'embuddy_voxel_tiles_v1', 'voxel_size': self.voxel_size,
                    'points': self.count, 'frames': self.frames,
                    'tiles': {self.name(k): n for k, n in self.index.items()}}
        temp = self.root / 'index.json.tmp'
        temp.write_text(json.dumps(document))
        temp.replace(self.root / 'index.json')
        self.checkpoints += 1

    def export(self, path):
        self.checkpoint()
        def blocks():
            for key in sorted(self.index):
                data = self.cache.get(key)
                if data is None:
                    data = np.load(self.root / self.name(key), allow_pickle=False)
                yield data['point']
        if self.count:
            write_pcd(path, self.count, blocks())

    def status(self):
        return {'frames': self.frames, 'voxels': self.count, 'tiles': len(self.index),
                'cache_bytes': self.cache_bytes, 'cache_budget_bytes': self.cache_budget,
                'checkpoints': self.checkpoints, 'capacity_drops': 0}
