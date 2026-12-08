"""Optional per-map 3D ignore zones for dynamic walls/doors during localization."""
import json
from pathlib import Path
import numpy as np

IGNORE_ZONES_FILENAME = 'localization_ignore_zones.json'


def normalize_ignore_zones(raw):
    """Validate and normalize ignore zone dicts into polygon_xy + optional z_min/z_max."""
    if isinstance(raw, dict):
        items = raw.get('zones') or []
    elif isinstance(raw, list):
        items = raw
    else:
        return []
    zones = []
    for idx, item in enumerate(items):
        if not isinstance(item, dict) or item.get('enabled', True) is False:
            continue
        poly = item.get('polygon_xy')
        if poly is None and isinstance(item.get('box'), dict):
            box = item['box']
            try:
                x0, x1 = float(box['x_min']), float(box['x_max'])
                y0, y1 = float(box['y_min']), float(box['y_max'])
                poly = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
            except (KeyError, TypeError, ValueError):
                continue
        if not isinstance(poly, list) or len(poly) < 3:
            continue
        try:
            pts = np.asarray([[float(p[0]), float(p[1])] for p in poly], dtype=np.float64)
        except (IndexError, TypeError, ValueError):
            continue
        if pts.shape[1] != 2 or not np.isfinite(pts).all():
            continue
        z_min = item.get('z_min')
        z_max = item.get('z_max')
        try:
            z_min = None if z_min is None else float(z_min)
            z_max = None if z_max is None else float(z_max)
        except (TypeError, ValueError):
            continue
        if (z_min is not None and not np.isfinite(z_min)) or (z_max is not None and not np.isfinite(z_max)):
            continue
        if z_min is not None and z_max is not None and z_min > z_max:
            z_min, z_max = z_max, z_min
        zones.append({
            'id': str(item.get('id') or f'zone_{idx + 1}'),
            'name': str(item.get('name') or f'定位忽略区 {idx + 1}'),
            'enabled': True,
            'polygon_xy': pts.tolist(),
            'z_min': z_min,
            'z_max': z_max,
        })
    return zones


def load_ignore_zones(map_directory):
    """Load enabled localization ignore zones from <map_directory>/localization_ignore_zones.json."""
    if not map_directory:
        return []
    path = Path(map_directory) / IGNORE_ZONES_FILENAME
    if not path.is_file():
        return []
    try:
        raw = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return []
    return normalize_ignore_zones(raw)


def _points_in_polygon_2d(xy, polygon):
    """Vectorized 2D ray-casting point-in-polygon check."""
    poly = np.asarray(polygon, dtype=np.float64)
    x = xy[:, 0]
    y = xy[:, 1]
    min_x, min_y = poly.min(axis=0)
    max_x, max_y = poly.max(axis=0)
    bbox = (x >= min_x) & (x <= max_x) & (y >= min_y) & (y <= max_y)
    if not bbox.any():
        return np.zeros(len(xy), dtype=bool)
    bx = x[bbox]
    by = y[bbox]
    inside = np.zeros(len(bx), dtype=bool)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        cond = (y1 > by) != (y2 > by)
        if not cond.any():
            continue
        x_int = x1 + (by[cond] - y1) * (x2 - x1) / (y2 - y1)
        inside[cond] ^= bx[cond] < x_int
    result = np.zeros(len(xy), dtype=bool)
    result[bbox] = inside
    return result


def points_in_ignore_zones(points, zones):
    """Return boolean mask of 3D points (N, 3) falling inside any enabled ignore zone."""
    pts = np.asarray(points, dtype=np.float64)
    if not len(pts) or not zones:
        return np.zeros(len(pts), dtype=bool)
    mask = np.zeros(len(pts), dtype=bool)
    xy = pts[:, :2]
    z = pts[:, 2]
    for zone in zones:
        if not zone.get('enabled', True):
            continue
        z_ok = np.ones(len(pts), dtype=bool)
        if zone.get('z_min') is not None:
            z_ok &= z >= zone['z_min']
        if zone.get('z_max') is not None:
            z_ok &= z <= zone['z_max']
        if not z_ok.any():
            continue
        sub_mask = _points_in_polygon_2d(xy[z_ok], zone['polygon_xy'])
        if sub_mask.any():
            idx = np.flatnonzero(z_ok)
            mask[idx[sub_mask]] = True
    return mask


def grid_ignore_masks(origin, resolution, width, height, plane, bands, zones):
    """Build (len(bands), height, width) boolean ignore masks on a PlanarCandidates 2D grid."""
    masks = np.zeros((len(bands), height, width), dtype=bool)
    if not zones:
        return masks
    xs = origin[0] + (np.arange(width, dtype=np.float64) + 0.5) * resolution
    ys = origin[1] + (np.arange(height, dtype=np.float64) + 0.5) * resolution
    gx, gy = np.meshgrid(xs, ys)
    flat_xy = np.column_stack([gx.ravel(), gy.ravel()])
    n, d, _ = plane
    z_floor = -(d + n[0] * gx + n[1] * gy) / n[2]
    for zone in zones:
        if not zone.get('enabled', True):
            continue
        poly_mask = _points_in_polygon_2d(flat_xy, zone['polygon_xy']).reshape(height, width)
        if not poly_mask.any():
            continue
        z_min = -1e9 if zone.get('z_min') is None else float(zone['z_min'])
        z_max = 1e9 if zone.get('z_max') is None else float(zone['z_max'])
        for b_idx, (lo, hi) in enumerate(bands):
            band_hit = ((z_floor + hi) >= z_min) & ((z_floor + lo) <= z_max)
            masks[b_idx] |= poly_mask & band_hit
    return masks
