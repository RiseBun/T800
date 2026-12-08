"""Reference forward kinematics only; never publishes TF or robot commands."""
import argparse
import json
from pathlib import Path

import numpy as np
from ament_index_python.packages import get_package_share_directory


def rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * skew @ skew


def base_to_imu(chain, positions):
    """Return T_BASE_IMU: IMU coordinates mapped into LINK_BASE coordinates."""
    transform = np.eye(4)
    for joint in chain['joints']:
        origin = np.eye(4)
        roll, pitch, yaw = joint['rpy']
        origin[:3, :3] = (rotation([0, 0, 1], yaw) @ rotation([0, 1, 0], pitch)
                           @ rotation([1, 0, 0], roll))
        origin[:3, 3] = joint['xyz']
        motion = np.eye(4)
        if joint['index'] is not None:
            value = float(positions[joint['index']])
            if not np.isfinite(value):
                raise ValueError('Non-finite joint position')
            motion[:3, :3] = rotation(joint['axis'], value)
        transform = transform @ origin @ motion
    return transform


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--chain', type=Path, default=None)
    parser.add_argument('--joint-file', type=Path, default=None,
                        help='JSON list of 25 joint positions, in radians')
    parser.add_argument('--output', type=Path, default=None)
    args = parser.parse_args()
    path = args.chain or (Path(get_package_share_directory('embuddy_perception'))
                          / 'config/t800_head_chain.json')
    chain = json.loads(path.read_text())
    positions = json.loads(args.joint_file.read_text()) if args.joint_file else [0.0] * 25
    if len(positions) != 25:
        raise ValueError('Expected 25 joint positions for the reference T800 model')
    matrix = base_to_imu(chain, positions)
    zero = base_to_imu(chain, [0.0] * 25)
    # Independent nominal translation: sum of four URDF joint translations at q=0.
    if not np.allclose(zero[:3, 3], [0.039959, -0.02988, 0.561474], atol=1e-9):
        raise ValueError('Reference model changed; re-audit nominal mount translation')
    report = {'source': chain['source'], 'model_commit': chain['model_commit'],
              'status': chain['status'], 'joint_indices': [12, 23, 24],
              'T_BASE_IMU': matrix.tolist(),
              'T_IMU_BASE': np.linalg.inv(matrix).tolist(),
              'nominal_zero_joint_xyz_m': zero[:3, 3].tolist(),
              'note': 'Official reference kinematics; not physical calibration or synchronized TF.'}
    text = json.dumps(report, indent=2)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text)
    print(text)
