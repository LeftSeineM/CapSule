import numpy as np

import cv2 as cv

def project(cam, pixels, h, *, K, D, cf):
    ray = cv.undistortPoints(pixels.reshape(-1, 1, 2), K, D).reshape(-1, 2)
    t = cam[:3, 3]
    vec = np.c_[ray, np.ones(len(ray))] @ cam[:3, :3].T
    n = np.r_[-cf[:2], 1.0]
    denom = vec @ n
    if np.any(np.abs(denom) < 1e-10):
        raise ValueError("Ray is parallel to the work surface")
    return t + vec * ((h - n @ t) / denom)[:, None]

call = project
