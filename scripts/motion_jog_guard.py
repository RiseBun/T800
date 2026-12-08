"""Bounded manual jog policy; independent of ROS and navigation simulation."""
import math


ZERO = (0., 0., 0.)


def validate_command(direction, speed, duration, calibrate_forward=False, calibrate_motion=False,calibrate_turn=False):
    if direction not in ('forward', 'left', 'right'):
        raise ValueError('Only forward or in-place turns are commissioned')
    if calibrate_forward and direction!='forward':
        raise ValueError('Forward commissioning requires forward direction')
    if calibrate_turn and direction=='forward':raise ValueError('Turn commissioning requires left or right')
    commissioning = calibrate_forward or calibrate_motion or calibrate_turn
    cap = (.95 if commissioning else .12) if direction == 'forward' else (.5 if calibrate_turn else .3)
    if not math.isfinite(speed) or not 0 < speed <= cap:
        raise ValueError(f'Speed must be positive and <= {cap}')
    duration_cap = (3. if direction=='forward' else 2.) if commissioning else 1.
    if not math.isfinite(duration) or not .1 <= duration <= duration_cap:
        raise ValueError(f'Duration must be within 0.1..{duration_cap} seconds')
    return (speed, 0., 0.) if direction == 'forward' else (0., 0., speed if direction == 'left' else -speed)


def inhibit(snapshot, now, reference=None, commissioning=False):
    for key, age in [('motion', .7), ('joints', .2), ('feedback', .2), ('gamepad', .2), ('odom', .4), ('graph', .5)]:
        item = snapshot.get(key)
        if not item or not 0 <= now - item['at'] <= age:
            return 'stale_' + key
        if item.get('invalid'):
            return 'invalid_' + key
    if snapshot['motion']['state'] != 'rl_basic':
        return 'motion_mode_changed'
    pad = snapshot['gamepad']
    if not pad['connected']:
        return 'gamepad_disconnected'
    if any(pad['digital']) or any(abs(v) > .18 for v in pad['analog']):
        return 'manual_takeover'
    graph = snapshot['graph']
    if graph['competitors'] or graph['subscribers'] != 1:
        return 'control_graph_changed'
    joints = snapshot['joints']['position']
    command = snapshot['feedback']['position']
    product=snapshot.get('product','t800')
    if product not in ['t800','t800pro']:return 'unknown_product'
    count,indices=(43,(12,41,42)) if product=='t800pro' else (25,(12,23,24))
    if len(joints) != count or len(command) != count:
        return 'joint_layout_changed'
    if not all(math.isfinite(v) for v in joints + command + pad['analog']):
        return 'nonfinite_feedback'
    def actual_limit(i):
        if commissioning:
            return .35 if i == 12 else .20
        return .10 if i == 12 else .08
    cmd_limit = .20 if commissioning else .08
    if any(abs(command[i]) > cmd_limit or abs(joints[i] - command[i]) > actual_limit(i) for i in indices):
        return 'head_or_waist_not_neutral'
    if reference:
        for name, current in [('joints', joints), ('feedback', command)]:
            if any(abs(current[i] - reference[name][i]) > (actual_limit(i) if name=='joints' else cmd_limit) for i in indices):
                return 'head_or_waist_changed'
    return ''


class JogGuard:
    def __init__(self, direction, speed, duration, calibrate_forward=False, calibrate_motion=False,calibrate_turn=False):
        self.target = validate_command(direction, speed, duration, calibrate_forward, calibrate_motion,calibrate_turn)
        self.commissioning = calibrate_forward or calibrate_motion or calibrate_turn
        self.duration = duration
        self.started = None
        self.reference = None
        self.fault = ''
        self.interrupted = False
        self.previous = None
        self.finished = False

    def start(self, now, snapshot):
        if self.started is not None:
            raise ValueError('A jog cannot restart; launch a new explicit request')
        reason = inhibit(snapshot, now)
        if reason:
            raise ValueError(reason)
        self.reference = {k: list(snapshot[k]['position']) for k in ['joints', 'feedback']}
        self.started = now
        self.previous = now

    def tick(self, now, snapshot):
        if self.started is None or self.finished:
            return ZERO
        gap = now - self.previous
        self.previous = now
        if gap < 0 or gap > .08:
            self.fault = self.fault or 'writer_deadline_missed'
        self.fault = self.fault or inhibit(snapshot, now, self.reference, self.commissioning)
        if self.interrupted:
            self.fault = self.fault or 'cancelled'
        elapsed = now - self.started
        if self.fault or elapsed >= self.duration:
            self.finished = True
            return ZERO
        # Ramp up within the short pulse; stopping is immediate zero command.
        fraction = min(1., max(0., elapsed / .2))
        return tuple(v * fraction for v in self.target)
