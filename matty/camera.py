"""OAK factory calibration and nominal Matty mounting geometry."""

import hashlib
import json
import re
from pathlib import Path

import numpy as np
from osgar.lib import quaternion as quat

RAW_TO_FUSED = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]])
OPTICAL_TO_BODY = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])


def settings_from_calibration(path):
    raw = Path(path).read_bytes()
    calibration = json.loads(raw)
    queries = calibration['queried']
    imu_to_left = np.asarray(queries['imu_to_left_metres'])[:3, :3]
    rectification = np.asarray(queries['left_rectification_rotation'])
    front_from_fused = OPTICAL_TO_BODY @ rectification @ imu_to_left @ RAW_TO_FUSED.T
    np.testing.assert_allclose(front_from_fused.T @ front_from_fused, np.eye(3), atol=1e-5)
    if np.linalg.det(front_from_fused) < 0:
        raise ValueError('Calibration rotation has negative determinant')
    return dict(front_from_fused=quat.from_rotation_matrix(front_from_fused.tolist()),
                rear_from_esp=quat.identity(), wheel_order=[0, 1, 2, 3],
                front_axle=.16, rear_axle=.16, track=.315, housing_offset=[.21, 0, .16],
                geometry_verified=False,
                geometry_id=f'{calibration["device_id"]}:factory-{hashlib.sha256(raw).hexdigest()[:12]}:'
                            'nominal-front-mount-firmware-wheel-order-planar-v1')


def robot_calibration_path(prefix):
    if not isinstance(prefix, str) or not re.fullmatch(r'm[0-9]+-', prefix):
        raise ValueError('Set OSGAR_LOGS_PREFIX to the robot ID including the trailing dash, e.g. m04-')
    path = Path(__file__).parent / 'calibration' / (prefix + 'oak-calibration.json')
    if not path.is_file():
        raise FileNotFoundError(f'No OAK calibration for {prefix} at {path}')
    return path


def robot_calibration(prefix):
    return settings_from_calibration(robot_calibration_path(prefix))
