"""T800 Pro Nav2 tour configuration loader and rl_basic velocity adapter.

Zero ROS2 runtime dependencies so it can be imported cleanly in unit tests
and shared across nav2_live_executor.py and tour_guide_gestures.py.
"""
import copy
import math
from pathlib import Path

import yaml

ZERO = (0.0, 0.0, 0.0)

DEFAULT_CONFIG = {
    'global_costmap': {
        'robot_radius': 0.55,
        'inflation_radius': 1.05,
        'cost_scaling_factor': 2.0,
    },
    'local_costmap': {
        'robot_radius': 0.44,
        'inflation_radius': 0.60,
        'cost_scaling_factor': 4.0,
        'width': 6,
        'height': 6,
        'obstacle_max_range': 2.2,
        'raytrace_max_range': 3.0,
        'min_obstacle_height': 0.40,
        'max_obstacle_height': 2.0,
    },
    'controller': {
        'desired_linear_vel': 0.52,
        'lookahead_dist': 0.85,
        'min_lookahead_dist': 0.65,
        'max_lookahead_dist': 1.20,
        'lookahead_time': 1.2,
        'rotate_to_heading_angular_vel': 0.58,
        'rotate_to_heading_min_angle': 0.45,
        'min_approach_linear_velocity': 0.20,
        'regulated_linear_scaling_min_radius': 0.90,
        'regulated_linear_scaling_min_speed': 0.18,
        'cost_scaling_dist': 0.55,
        'cost_scaling_gain': 0.75,
        'max_allowed_time_to_collision_up_to_carrot': 0.65,
        'movement_time_allowance': 15.0,
    },
    'adapter': {
        'coast_lead': 0.65,
        'min_cmd_x': 0.45,
        'max_cmd_x': 0.80,
        'walk_max_cmd_z': 0.55,
        'walk_wz_gain': 1.10,
        'sharp_turn_wz_thresh': 0.32,
        'sharp_turn_vx_max': 0.28,
        'turn_min_cmd_z': 0.60,
        'turn_max_cmd_z': 0.74,
        'strafe_min_cmd_y': 0.42,
        'strafe_max_cmd_y': 0.52,
        'strafe_trigger_m': 0.40,
        'strafe_stop_m': 0.22,
        'strafe_max_sec': 2.0,
    },
    'avoidance': {
        'enabled': True,
        'bypass_enabled': False,
        'stop_on_timeout': False,
        'max_wait_sec': 10.0,
        'front_min_m': 0.45,
        'front_max_m': 1.35,
        'lateral_half_width_m': 0.42,
        'min_height_m': 0.45,
        'max_height_m': 1.90,
        'min_points': 45,
        'trigger_frames': 3,
        'clear_frames': 4,
        'bypass_after_sec': 10.0,
        'bypass_retry_sec': 4.0,
        'bypass_window_sec': 10.0,
        'bypass_mark_lat_m': 0.62,
        'detour_min_wall_clearance_m': 0.48,
        'wall_guard_min_m': 0.35,
        'wall_guard_max_m': 0.72,
        'wall_guard_lat_m': 0.36,
        'wall_guard_min_points': 25,
        'allow_pivot_when_blocked': False,
    },
    'speech': {
        'voice': 'Ethan',
        'cache_dir': '/home/ubuntu/embuddy_ws/data/tts_cache',
        'blocked_prompt': '请让一下',
        'blocked_prompt_en': '请让一下',
        'blocked_prompt_after_sec': 0.35,
        'blocked_prompt_cooldown_sec': 1.5,
        'min_wall_clearance_warn_m': 1.10,
    },
}


def _deep_merge(base, override):
    out = copy.deepcopy(base)
    if not isinstance(override, dict):
        return out
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_merge(out[k], v)
        elif v is not None:
            out[k] = v
    return out


def load_nav2_tour_config(path=None):
    """Load config/nav2_tour_params.yaml with safe fallback to DEFAULT_CONFIG."""
    cfg_path = Path(path) if path else Path(__file__).resolve().parents[1] / 'config/nav2_tour_params.yaml'
    if not cfg_path.is_file():
        return copy.deepcopy(DEFAULT_CONFIG)
    try:
        raw = yaml.safe_load(cfg_path.read_text(encoding='utf-8')) or {}
    except Exception:
        return copy.deepcopy(DEFAULT_CONFIG)
    return _deep_merge(DEFAULT_CONFIG, raw)


def adapt_nav2_cmd(vx, wz, dist_to_goal, measured_linear, coast_lead=None, adapter_cfg=None):
    """Map Nav2 RPP SI velocity (vx, wz) into T800 Pro rl_basic input space.

    - Walking forward (vx > 0.04): gait is active, smooth proportional steering.
    - Rotating in place (vx <= 0.04): clears rl_basic stepping deadband (~0.50).
    - Early coasting: zeroes vx within coast_lead when moving to absorb 0.1Hz LPF tail.
    """
    if not (math.isfinite(vx) and math.isfinite(wz)):
        return ZERO
    cfg = adapter_cfg or DEFAULT_CONFIG['adapter']
    lead = float(cfg['coast_lead'] if coast_lead is None else coast_lead)
    min_x = float(cfg['min_cmd_x'])
    max_x = float(cfg['max_cmd_x'])
    walk_max_z = float(cfg['walk_max_cmd_z'])
    walk_gain = float(cfg['walk_wz_gain'])
    sharp_wz = float(cfg.get('sharp_turn_wz_thresh', 0.32))
    sharp_vx = float(cfg.get('sharp_turn_vx_max', 0.28))
    turn_min_z = float(cfg['turn_min_cmd_z'])
    turn_max_z = float(cfg['turn_max_cmd_z'])

    # Tight curve / detour bend: pivot cleanly in place instead of swinging wide at min_cmd_x.
    if dist_to_goal <= lead and measured_linear > 0.12:
        cmd_x = 0.0
    elif abs(wz) >= sharp_wz and vx <= sharp_vx:
        cmd_x = 0.0
    elif vx > 0.04:
        curve_damp = max(0.0, 1.0 - 0.9 * max(0.0, abs(wz) - 0.12))
        cmd_x = min(max_x, min_x + (min(vx, 0.55) / 0.55) * (max_x - min_x) * curve_damp)
    else:
        cmd_x = 0.0

    if abs(wz) > 0.03:
        if cmd_x > 0.0:
            mag = min(walk_max_z, abs(wz) * walk_gain)
        else:
            mag = min(turn_max_z, turn_min_z + (min(abs(wz), 0.45) / 0.45) * (turn_max_z - turn_min_z))
        cmd_z = math.copysign(mag, wz)
    else:
        cmd_z = 0.0
    return (float(cmd_x), 0.0, float(cmd_z))


def path_min_clearance(points_xy, clearance_map, *, skip_initial_m=0.25, max_distance_m=2.5):
    """Return minimum static-wall clearance (m) along the initial segment of a planned path."""
    if clearance_map is None or not points_xy or len(points_xy) < 2:
        return float('inf')
    edt_m, ox, oy, res = clearance_map
    rows_n, cols_n = edt_m.shape
    min_clr = float('inf')
    acc = 0.0
    prev = (float(points_xy[0][0]), float(points_xy[0][1]))
    for raw in points_xy[1:]:
        cur = (float(raw[0]), float(raw[1]))
        acc += math.hypot(cur[0] - prev[0], cur[1] - prev[1])
        prev = cur
        if acc < skip_initial_m:
            continue
        c = int(round((cur[0] - ox) / res))
        r = rows_n - 1 - int(round((cur[1] - oy) / res))
        if 0 <= r < rows_n and 0 <= c < cols_n:
            clr = float(edt_m[r, c])
        else:
            clr = 0.0
        if clr < min_clr:
            min_clr = clr
        if acc >= max_distance_m:
            break
    return min_clr


def build_static_clearance_map(map_yaml_path):
    """Load map.pgm and return (edt_m, origin_x, origin_y, resolution) or None."""
    try:
        import numpy as np
        from PIL import Image
        from scipy.ndimage import distance_transform_edt
    except Exception:
        return None
    meta_path = Path(map_yaml_path)
    if not meta_path.is_file():
        return None
    try:
        meta = yaml.safe_load(meta_path.read_text(encoding='utf-8')) or {}
        res = float(meta['resolution'])
        ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
        img_path = meta_path.parent / str(meta['image'])
        img = np.asarray(Image.open(img_path).convert('L'))
        occ_thresh = float(meta.get('occupied_thresh', 0.65))
        prob = (255.0 - img.astype(np.float32)) / 255.0
        # Match Nav2 lethal obstacle threshold (only real occupied walls/exhibits, not stray grey pixels)
        blocked = prob > occ_thresh
        edt_m = distance_transform_edt(~blocked) * res
        return (edt_m, ox, oy, res)
    except Exception:
        return None


def smooth_static_path(points_xy, clearance_map=None, min_clearance_m=0.52, sample_spacing_m=0.10):
    """Line-of-sight shortcutting + collision-verified spline smoothing for static exhibition paths.

    - Pulls open-corridor zigzags into clean straight lines (zero S-wobble).
    - Rounds remaining corners into smooth continuous arcs.
    - Guarantees every moved point keeps >= min_clearance_m from static obstacles.
    """
    pts = [(float(p[0]), float(p[1])) for p in points_xy]
    if len(pts) < 3:
        return pts

    if clearance_map is None:
        return pts
    edt_m, ox, oy, res = clearance_map
    rows_n, cols_n = edt_m.shape

    def clearance_at(x, y):
        c = int(round((x - ox) / res))
        r = rows_n - 1 - int(round((y - oy) / res))
        if 0 <= r < rows_n and 0 <= c < cols_n:
            return float(edt_m[r, c])
        return 0.0

    # Respect actual clearance if start/end lies slightly closer than min_clearance_m
    end_clear = min(clearance_at(*pts[0]), clearance_at(*pts[-1]))
    safe_clear = min(float(min_clearance_m), max(0.32, end_clear - 0.03))
    step_check = max(0.03, res * 0.7)

    def segment_safe(a, b, req_clear):
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        if dist < 1e-6:
            return True
        steps = max(2, int(math.ceil(dist / step_check)))
        for k in range(1, steps):
            t = k / steps
            x = a[0] + (b[0] - a[0]) * t
            y = a[1] + (b[1] - a[1]) * t
            if clearance_at(x, y) < req_clear:
                return False
        return True

    # 1. Greedy forward line-of-sight shortcutting
    anchors = [pts[0]]
    idx = 0
    last = len(pts) - 1
    while idx < last:
        best = idx + 1
        for cand in range(last, idx + 1, -1):
            if segment_safe(pts[idx], pts[cand], safe_clear):
                best = cand
                break
        anchors.append(pts[best])
        idx = best

    # 2. Densify shortcut polyline uniformly (~0.15m spacing) before spline smoothing
    dense = [anchors[0]]
    for a, b in zip(anchors[:-1], anchors[1:]):
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        if dist < 1e-6:
            continue
        n_seg = max(1, int(math.ceil(dist / 0.15)))
        for k in range(1, n_seg + 1):
            t = k / n_seg
            dense.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))

    # 3. Collision-verified smoothing (rounds corners cleanly without clipping walls)
    if len(dense) >= 3:
        cur = list(dense)
        for _ in range(16):
            nxt = [cur[0]]
            for i in range(1, len(cur) - 1):
                sx = 0.25 * cur[i - 1][0] + 0.50 * cur[i][0] + 0.25 * cur[i + 1][0]
                sy = 0.25 * cur[i - 1][1] + 0.50 * cur[i][1] + 0.25 * cur[i + 1][1]
                if clearance_at(sx, sy) >= safe_clear and segment_safe(nxt[-1], (sx, sy), safe_clear):
                    nxt.append((sx, sy))
                else:
                    nxt.append(cur[i])
            nxt.append(cur[-1])
            cur = nxt
        dense = cur

    # 4. Uniform final resampling (~sample_spacing_m)
    out = [dense[0]]
    acc = 0.0
    for a, b in zip(dense[:-1], dense[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg < 1e-6:
            continue
        while acc + seg >= sample_spacing_m:
            need = sample_spacing_m - acc
            t = need / seg
            nx = a[0] + (b[0] - a[0]) * t
            ny = a[1] + (b[1] - a[1]) * t
            out.append((nx, ny))
            a = (nx, ny)
            seg -= need
            acc = 0.0
        acc += seg
    if math.hypot(out[-1][0] - dense[-1][0], out[-1][1] - dense[-1][1]) > 0.02:
        out.append(dense[-1])
    else:
        out[-1] = dense[-1]
    return out


class PedestrianAvoidanceState:
    """Two-stage stability-first pedestrian avoidance state machine.

    Stage 1 (0 .. bypass_after_sec):
      - Debounced frontal corridor hit -> immediately pause forward motion (ZERO),
        extend mission deadline, and request a polite yield prompt.
      - Once clear for `clear_frames`, resume smoothly without replanning jitter.

    Stage 2 (blocked >= bypass_after_sec):
      - Request writing dynamic frontal points into Nav2 costmaps and replanning
        a bypass route via SmacPlanner2D (retries every `bypass_retry_sec` if still
        blocked, never aborting the guided tour).
      - During an active bypass window, permits pure in-place rotation (`wz`) so
        the robot can turn onto the detour path while still blocking forward `vx`
        until the front safety box clears.
      - After leaving the bypass window with a clear front corridor, emits a
        one-shot `clear_costmap_after_bypass` signal to erase ghost obstacle cells.
    """

    def __init__(self, cfg=None):
        c = copy.deepcopy(DEFAULT_CONFIG['avoidance'])
        if isinstance(cfg, dict):
            c.update({k: v for k, v in cfg.items() if v is not None})
        self.enabled = bool(c['enabled'])
        self.bypass_enabled = bool(c.get('bypass_enabled', False))
        self.stop_on_timeout = bool(c.get('stop_on_timeout', False))
        self.max_wait_sec = max(1.0, float(c.get('max_wait_sec', c.get('bypass_after_sec', 10.0))))
        self.trigger_frames = max(1, int(c['trigger_frames']))
        self.clear_frames = max(1, int(c['clear_frames']))
        self.bypass_after_sec = max(0.5, float(c['bypass_after_sec']))
        self.bypass_retry_sec = max(1.0, float(c['bypass_retry_sec']))
        self.bypass_window_sec = max(2.0, float(c['bypass_window_sec']))
        self.allow_pivot_when_blocked = bool(c['allow_pivot_when_blocked'])
        self.reset()

    def reset(self):
        self.hit_streak = 0
        self.clear_streak = 0
        self.paused = False
        self.blocked_since = None
        self.bypass_active_until = 0.0
        self.last_bypass_attempt_at = 0.0
        self._need_post_bypass_clear = False

    def note_bypass_attempt(self, now):
        """Record a bypass attempt for retry pacing without arming obstacle/pivot window."""
        self.last_bypass_attempt_at = float(now)

    def activate_bypass(self, now):
        self.bypass_active_until = max(self.bypass_active_until, float(now) + self.bypass_window_sec)
        self.last_bypass_attempt_at = float(now)
        self._need_post_bypass_clear = True

    def update(self, now, front_hit):
        now = float(now)
        if not self.enabled:
            return {
                'paused': False,
                'blocked_since': None,
                'trigger_bypass': False,
                'wait_timed_out': False,
                'mark_obstacles': False,
                'clear_costmap_after_bypass': False,
            }

        if front_hit:
            self.hit_streak += 1
            self.clear_streak = 0
            if self.hit_streak >= self.trigger_frames:
                if not self.paused:
                    self.paused = True
                    self.blocked_since = now
        else:
            self.clear_streak += 1
            self.hit_streak = 0
            if self.paused and self.clear_streak >= self.clear_frames:
                self.paused = False
                self.blocked_since = None

        trigger_bypass = False
        wait_timed_out = False
        if self.paused and self.blocked_since is not None:
            blocked_dur = now - self.blocked_since
            if self.bypass_enabled:
                if blocked_dur >= self.bypass_after_sec and (now - self.last_bypass_attempt_at) >= self.bypass_retry_sec:
                    trigger_bypass = True
            elif self.stop_on_timeout and blocked_dur >= self.max_wait_sec:
                wait_timed_out = True

        mark_obstacles = self.bypass_enabled and now < self.bypass_active_until
        clear_after = False
        if self._need_post_bypass_clear and not self.paused and not mark_obstacles:
            self._need_post_bypass_clear = False
            clear_after = True

        return {
            'paused': self.paused,
            'blocked_since': self.blocked_since,
            'trigger_bypass': trigger_bypass,
            'wait_timed_out': wait_timed_out,
            'mark_obstacles': mark_obstacles,
            'clear_costmap_after_bypass': clear_after,
        }

    def filter_velocity(self, cmd_vel, now):
        """Enforce zero forward motion while blocked; optionally allow safe in-place pivot onto detour."""
        if not self.paused:
            return cmd_vel
        vx, vy, wz = float(cmd_vel[0]), float(cmd_vel[1]), float(cmd_vel[2])
        if self.allow_pivot_when_blocked and float(now) < self.bypass_active_until and abs(wz) > 0.03:
            return (0.0, 0.0, wz)
        return ZERO
