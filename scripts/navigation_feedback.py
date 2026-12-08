"""Commit localization pose/transform only as one exact source-stamp pair."""
from collections import OrderedDict


class PoseTransformPairs:
    def __init__(self,capacity=20):
        self.capacity=capacity;self.pending={'pose':OrderedDict(),'transform':OrderedDict()};self.accepted=None

    def push(self,kind,stamp,entry):
        pending=self.pending[kind];pending[stamp]=entry
        while len(pending)>self.capacity:pending.popitem(last=False)
        if stamp not in self.pending['pose'] or stamp not in self.pending['transform']:return None
        if self.accepted is not None and stamp<=self.accepted:return None
        self.accepted=stamp
        return {key:values[stamp] for key,values in self.pending.items()}
