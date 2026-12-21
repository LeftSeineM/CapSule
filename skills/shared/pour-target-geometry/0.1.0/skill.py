"""Coordinate-safe geometry for the EX001-85 right-pour handoff.

All vectors and poses are in one caller-selected frame, in metres. This
module computes targets only. The caller owns observations, IK, whole-arm
clearance, execution and feedback.
"""

import numpy as np
from scipy.spatial.transform import Rotation


def _vector(value, name):
    vector = np.asarray(value, dtype=float)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise ValueError(f'{name} must be a finite 3-vector')
    return vector


def _rotation(value, name):
    matrix = np.asarray(value, dtype=float)
    if (matrix.shape != (3, 3) or not np.isfinite(matrix).all()
            or not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(matrix), 1., atol=1e-5)):
        raise ValueError(f'{name} must be a proper 3D rotation')
    return matrix


def targets(angle_deg, *, observed_bottle_rotation, head_right, up,
            approach_outlet, pour_outlet, outlet_in_bottle,
            bottle_from_tcp, upright_yaw_deg, toward_robot_deg):
    """Return caller-frame bottle and TCP targets for one validated pour angle.

    head_right is camera-image right transformed into the caller frame.
    up is the gravity-opposed direction. approach_outlet and pour_outlet
    come from the observed bowl, lid sweep and reachable corridor. The
    bottle_from_tcp transform comes from a successful observed proof lift.
    The same geometry supports return to upright by visiting angles in
    reverse order. Inputs do not contain any simulated default coordinates.
    """
    angles = np.array([angle_deg, upright_yaw_deg, toward_robot_deg], dtype=float)
    if not np.isfinite(angles).all() or not 0. <= angle_deg <= 180. or abs(toward_robot_deg) >= 90.:
        raise ValueError('Pour angles are invalid or point outside the right side')
    up = _vector(up, 'up')
    if np.linalg.norm(up) < 1e-8:
        raise ValueError('up has zero length')
    up = up / np.linalg.norm(up)
    right = _vector(head_right, 'head_right')
    right = right - right.dot(up) * up
    if np.linalg.norm(right) < 1e-8:
        raise ValueError('The head view has no horizontal right direction')
    right = right / np.linalg.norm(right)
    toward = np.cross(right, up)
    azimuth = np.deg2rad(toward_robot_deg)
    tip_direction = np.cos(azimuth) * right + np.sin(azimuth) * toward
    tilt_axis = np.cross(up, tip_direction)

    observed = _rotation(observed_bottle_rotation, 'observed_bottle_rotation')
    upright = Rotation.from_rotvec(np.deg2rad(upright_yaw_deg) * up).as_matrix() @ observed
    rotation = Rotation.from_rotvec(np.deg2rad(angle_deg) * tilt_axis).as_matrix() @ upright
    approach = _vector(approach_outlet, 'approach_outlet')
    pour = _vector(pour_outlet, 'pour_outlet')
    outlet = pour + (approach - pour) * np.cos(np.deg2rad(min(angle_deg, 90.)))

    bottle = np.eye(4)
    bottle[:3, :3] = rotation
    bottle[:3, 3] = outlet - rotation @ _vector(outlet_in_bottle, 'outlet_in_bottle')
    transform = np.asarray(bottle_from_tcp, dtype=float)
    if (transform.shape != (4, 4) or not np.isfinite(transform).all()
            or not np.allclose(transform[3], [0., 0., 0., 1.])):
        raise ValueError('bottle_from_tcp must be a finite homogeneous transform')
    _rotation(transform[:3, :3], 'bottle_from_tcp rotation')
    return bottle, bottle @ transform
