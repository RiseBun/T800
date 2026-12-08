"""Check transform recovery, outlier tolerance and unsafe match rejection."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from embuddy_mapping.registration import MapRegistration, transform_points
from embuddy_mapping.planar_candidates import PlanarCandidates


def room(seed=42):
    rng = np.random.default_rng(seed)
    a = rng.uniform([-3, -2, 0], [4, 3, 3], (7000, 3))
    a[:2200, 2] = 0
    a[2200:4400, 0] = -3
    a[4400:6500, 1] = 3
    # Distinct interior geometry breaks the otherwise repetitive room surfaces.
    a[6500:] = rng.normal([1.3, 0.5, 1.1], [0.5, 0.35, 0.7], (500, 3))
    return a


def run():
    rng = np.random.default_rng(7)
    reference = room()
    target = MapRegistration(reference)
    truth = np.eye(4)
    truth[:3, :3] = Rotation.from_euler('xyz', [0.02, -0.025, 0.12]).as_matrix()
    truth[:3, 3] = [0.4, -0.24, 0.12]
    subset = reference[rng.choice(len(reference), 4800, replace=False)]
    source = transform_points(subset, np.linalg.inv(truth)) + rng.normal(0, 0.008, subset.shape)
    source = np.vstack([source, rng.uniform([-6, -5, -1], [6, 5, 4], (600, 3))])
    estimated, metrics = target.align(source, np.eye(4))
    translation_error = float(np.linalg.norm(estimated[:3, 3] - truth[:3, 3]))
    rotation_error = float(Rotation.from_matrix(estimated[:3, :3] @ truth[:3, :3].T).magnitude())
    assert metrics['accepted'], metrics
    assert translation_error < 0.03 and rotation_error < 0.02, (translation_error, rotation_error)
    floor = rng.uniform([-3, -3, 0], [3, 3, 0], (4000, 3))
    _, floor_metrics = MapRegistration(floor).align(floor, np.eye(4))
    assert not floor_metrics['accepted'] and 'degenerate' in floor_metrics['reason'], floor_metrics
    _, missing = target.align(reference + 30, np.eye(4))
    assert not missing['accepted'], missing
    _, excessive = target.align(source, np.eye(4), max_correction_m=0.1)
    assert not excessive['accepted'] and 'initialization' in excessive['reason'], excessive
    # Verify per-map ignore zones: open/closed door wall at x=-3 (z>=0.15) does not break alignment
    door_zones = [{'id': 'door_wall', 'name': 'Door Wall', 'enabled': True,
                   'polygon_xy': [[-2.6, -2.5], [-2.6, 3.5], [-10.0, 3.5], [-10.0, -2.5]],
                   'z_min': 0.15, 'z_max': 3.5}]
    door_open = reference.copy()
    on_left_wall = (door_open[:, 0] <= -2.9) & (door_open[:, 2] >= 0.15)
    door_open[on_left_wall, 0] -= 4.0  # rays pass 4m through open doorway
    _, open_no_zone = target.align(door_open, np.eye(4), min_overlap=0.75)
    assert not open_no_zone['accepted'], open_no_zone
    target_zoned = MapRegistration(reference, ignore_zones=door_zones)
    _, closed_zoned = target_zoned.align(reference, np.eye(4), min_overlap=0.75)
    assert closed_zoned['accepted'] and closed_zoned['ignored_points'] > 500, closed_zoned
    _, open_zoned = target_zoned.align(door_open, np.eye(4), min_overlap=0.75)
    assert open_zoned['accepted'] and open_zoned['overlap'] > 0.90 and open_zoned['ignored_points'] > 500, open_zoned
    all_ignored = MapRegistration(reference, ignore_zones=[{'id': 'all', 'box': {'x_min': -10, 'x_max': 10, 'y_min': -10, 'y_max': 10}, 'z_min': -1, 'z_max': 5}])
    _, all_ign_metrics = all_ignored.align(reference, np.eye(4))
    assert not all_ign_metrics['accepted'] and 'ignore zones' in all_ign_metrics['reason'], all_ign_metrics
    planar_zoned = PlanarCandidates(reference, ignore_zones=door_zones)
    assert planar_zoned.ignore_masks is not None and bool(planar_zoned.ignore_masks.any())
    report = {'success': True, 'translation_error_m': translation_error,
              'rotation_error_deg': float(np.degrees(rotation_error)), 'metrics': metrics,
              'checks': ['partial_overlap_with_outliers', 'known_transform_recovery',
                         'reject_floor_degeneracy', 'reject_nonoverlap', 'reject_large_correction',
                         'ignore_zones_open_and_closed_door', 'ignore_zones_min_static_guard'],
              'scope': 'Synthetic geometry; not a robot localization accuracy measurement'}
    root = Path(__file__).resolve().parents[2] / 'data/localization_validation'
    root.mkdir(parents=True, exist_ok=True)
    (root / 'registration.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    run()
