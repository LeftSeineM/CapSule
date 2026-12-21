import numpy as np

def depth_image(depth, far=2.0):
    """Grey HxWx3 uint8 picture of a depth image: white near, dark at ``far`` metres, black where nothing is hit."""
    grey = np.where(depth > 0, 255 - np.clip(depth / far, 0, 1) * 200, 0).astype(np.uint8)
    return np.repeat(grey[:, :, None], 3, axis=2)

call = depth_image
