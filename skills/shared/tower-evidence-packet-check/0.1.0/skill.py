import numpy as np

class Hold(RuntimeError):
    """The active intent must be discarded and the scene observed again."""

def validate_packet(packet, previous=None, *, joint_limits):
    LIMIT = np.asarray(joint_limits, dtype=float)
    if LIMIT.shape != (2, 6) or not np.isfinite(LIMIT).all() or np.any(LIMIT[0] >= LIMIT[1]):
        raise ValueError("Invalid calibrated joint limits")
    for key in ('head', 'left', 'right'):
        frame = packet[key]
        if frame.dtype != np.uint8 or frame.ndim != 3 or frame.shape[-1] != 3 or (frame[::8, ::8].std() < 3):
            raise Hold('invalid camera ' + key)
    depth = packet['depth']
    if depth.dtype != np.uint16 or depth.shape != (360, 640) or np.count_nonzero(depth) < 5000:
        raise Hold('insufficient head depth')
    q, g = (np.asarray(packet['q']), np.asarray(packet['grip']))
    if q.shape != (2, 6) or g.shape != (2,) or (not np.isfinite(q).all()) or (not np.isfinite(g).all()):
        raise Hold('invalid encoders')
    if np.any(q < LIMIT[0] - 0.01) or np.any(q > LIMIT[1] + 0.01):
        raise Hold('joint reading outside calibration')
    if previous is not None:
        if any((not float(packet[key]) > float(previous[key]) for key in ('seq', 'stamp', 'published'))):
            raise Hold('stale sensor packet')

call = validate_packet
