"""Fast XY hull proposal with float64 containment; Qhull remains the fallback."""
import cv2
import numpy as np
from scipy.spatial import ConvexHull


def hull_indices(points):
    points = np.asarray(points, dtype=float)
    local = points - points.mean(axis=0)
    indices = cv2.convexHull(local.astype(np.float32), returnPoints=False)
    if indices is not None and len(indices) >= 3:
        indices = indices[:, 0]
        polygon = local[indices]
        edges = np.roll(polygon, -1, axis=0) - polygon
        # OpenCV proposes indices only. Keep original float64 coordinates and
        # reject any proposal which omits even a small outward observation.
        delta = local[:, None, :] - polygon[None, :, :]
        cross = edges[None, :, 0]*delta[:, :, 1] - edges[None, :, 1]*delta[:, :, 0]
        area = np.sum(polygon[:, 0]*np.roll(polygon[:, 1], -1)
                      - polygon[:, 1]*np.roll(polygon[:, 0], -1))
        if area > 0 and np.all(cross >= 0):
            return indices
    return ConvexHull(local).vertices
