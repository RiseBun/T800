"""Local 3D scan-to-map registration. Requires an approximate initial transform."""
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from .ignore_zones import normalize_ignore_zones, points_in_ignore_zones


def transform_points(points, transform):
    return points @ transform[:3, :3].T + transform[:3, 3]


def pose_matrix(position, quaternion):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    result[:3, 3] = position
    return result


def voxel_sample(points, size=0.08, limit=150000):
    points = np.asarray(points, dtype=np.float64)
    points = points[np.isfinite(points).all(axis=1)]
    if not len(points):
        return points.reshape(0, 3)
    _, indices = np.unique(np.floor(points / size).astype(np.int64), axis=0, return_index=True)
    result = points[indices]
    if len(result) > limit:
        result = result[np.linspace(0, len(result) - 1, limit, dtype=int)]
    return result


def load_pcd(path):
    """Read XYZ from this workspace's ASCII or uncompressed binary PCD exports."""
    path = Path(path).expanduser()
    if path.stat().st_size > 128 * 1024**2:
        raise ValueError('PCD exceeds the 128MiB loading limit')
    with path.open('rb') as stream:
        header = {}
        for _ in range(100):
            line = stream.readline()
            if not line:
                raise ValueError('Missing PCD DATA header')
            line = line.decode('ascii').strip()
            if not line or line.startswith('#'):
                continue
            name, *values = line.split()
            header[name.upper()] = values
            if name.upper() == 'DATA':
                break
        else:
            raise ValueError('Invalid PCD header')
        fields = header['FIELDS']
        if not all(name in fields for name in ['x', 'y', 'z']):
            raise ValueError('PCD must have x/y/z fields')
        counts = list(map(int, header.get('COUNT', ['1'] * len(fields))))
        if any(value != 1 for value in counts):
            raise ValueError('Only scalar PCD fields are supported')
        count = int(header['POINTS'][0])
        if count < 100 or count > 5000000:
            raise ValueError('PCD point count outside supported range')
        if header['DATA'] == ['ascii']:
            array = np.loadtxt(stream, ndmin=2)
            if array.shape != (count, len(fields)):
                raise ValueError('PCD size does not match its header')
            return array[:, [fields.index(name) for name in ['x', 'y', 'z']]]
        if header['DATA'] != ['binary']:
            raise ValueError('Use ASCII or binary PCD, not binary_compressed')
        sizes = list(map(int, header['SIZE']))
        types = header['TYPE']
        formats = [('<' + {'F': 'f', 'U': 'u', 'I': 'i'}[kind] + str(size))
                   for kind, size in zip(types, sizes)]
        dtype = np.dtype(list(zip(fields, formats)))
        raw = stream.read()
        if len(raw) != count * dtype.itemsize:
            raise ValueError('PCD binary length does not match its header')
        array = np.frombuffer(raw, dtype=dtype)
        return np.column_stack([array[name] for name in ['x', 'y', 'z']]).astype(float)


class MapRegistration:
    def __init__(self, points, voxel_size=0.08, ignore_zones=None):
        self.points = voxel_sample(points, voxel_size)
        if len(self.points) < 300:
            raise ValueError('Map needs at least 300 valid voxels')
        self.ignore_zones = normalize_ignore_zones(ignore_zones or [])
        self.tree = cKDTree(self.points)
        # PCA normal estimates support rejecting featureless floors/walls.
        _, indices = self.tree.query(self.points, k=12, workers=1)
        patches = self.points[indices]
        patches -= patches.mean(axis=1, keepdims=True)
        values, vectors = np.linalg.eigh(np.einsum('nki,nkj->nij', patches, patches))
        self.normals = vectors[:, :, 0]
        self.normal_valid = ((values[:, 1] > 1e-6) &
                             (values[:, 0] / np.maximum(values[:, 1], 1e-12) < 0.25))

    def align(self, source, initial, min_overlap=0.65, max_rmse=0.12,
              min_observability=0.001, max_correction_m=1.0, max_correction_rad=0.4):
        source = voxel_sample(source, 0.08, 6000)
        result = {'accepted': False, 'reason': '', 'source_points': len(source)}
        transform = np.asarray(initial, dtype=float).copy()
        if len(source) < 300:
            return transform, dict(result, reason='Too few source points')
        for distance in (0.75, 0.35, 0.18):
            for _ in range(18):
                moved = transform_points(source, transform)
                active = ~points_in_ignore_zones(moved, self.ignore_zones) if self.ignore_zones else np.ones(len(moved), dtype=bool)
                if active.sum() < 100:
                    return transform, dict(result, reason='Too few static points outside ignore zones')
                distances, matches = self.tree.query(moved, workers=1)
                valid = active & (distances < distance)
                if valid.sum() < 100:
                    return transform, dict(result, reason='Insufficient map overlap')
                # Trim the worst 10% to limit people and other changing geometry.
                valid &= distances <= np.quantile(distances[valid], 0.9)
                a, b = moved[valid], self.points[matches[valid]]
                center_a, center_b = a.mean(axis=0), b.mean(axis=0)
                u, _, vt = np.linalg.svd((a - center_a).T @ (b - center_b))
                rotation = vt.T @ u.T
                if np.linalg.det(rotation) < 0:
                    vt[-1] *= -1
                    rotation = vt.T @ u.T
                step = np.eye(4)
                step[:3, :3] = rotation
                step[:3, 3] = center_b - rotation @ center_a
                transform = step @ transform
                if np.linalg.norm(step[:3, 3]) < 0.0005 and Rotation.from_matrix(rotation).magnitude() < 0.0005:
                    break
        moved = transform_points(source, transform)
        ignored = points_in_ignore_zones(moved, self.ignore_zones) if self.ignore_zones else np.zeros(len(moved), dtype=bool)
        active = ~ignored
        active_count = int(active.sum())
        min_active = max(300, int(0.25 * len(source)))
        if active_count < min_active:
            return transform, dict(result, reason='Too few static points outside ignore zones',
                                   ignored_points=int(ignored.sum()), active_points=active_count)
        distances, matches = self.tree.query(moved, workers=1)
        inliers = active & (distances < 0.18)
        overlap = float(inliers.sum() / active_count)
        rmse = float(np.sqrt(np.mean(distances[inliers] ** 2))) if inliers.any() else float('inf')
        normal_inliers = inliers & self.normal_valid[matches]
        observability = 0.0
        if normal_inliers.sum() >= 100:
            p, n = moved[normal_inliers], self.normals[matches[normal_inliers]]
            p = p - p.mean(axis=0)
            radius = max(0.2, float(np.sqrt(np.mean(np.sum(p * p, axis=1)))))
            jacobian = np.column_stack([n, np.cross(p / radius, n)])
            eigenvalues = np.linalg.eigvalsh(jacobian.T @ jacobian / len(p))
            observability = float(max(0, eigenvalues[0]) / max(eigenvalues[-1], 1e-12))
        correction = transform @ np.linalg.inv(initial)
        # Measure correction at the observed scene, independent of world origin.
        shift = float(np.linalg.norm(moved[active].mean(axis=0) - transform_points(source[active], initial).mean(axis=0)))
        angle = float(Rotation.from_matrix(correction[:3, :3]).magnitude())
        reason = ''
        if overlap < min_overlap:
            reason = 'Map overlap below threshold'
        elif rmse > max_rmse:
            reason = 'Alignment residual above threshold'
        elif observability < min_observability:
            reason = 'Geometry is degenerate; look at walls and distinct objects'
        elif shift > max_correction_m or angle > max_correction_rad:
            reason = 'Correction exceeds local initialization range'
        result.update(accepted=not reason, reason=reason, overlap=overlap, rmse_m=rmse,
                      observability=observability, correction_m=shift, correction_rad=angle,
                      ignored_points=int(ignored.sum()), active_points=active_count)
        return transform, result
