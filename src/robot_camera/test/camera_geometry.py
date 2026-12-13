"""Independent pinhole and pixel-cell checks for the surveyed qualification scene."""

from collections import deque

import numpy as np


def project_marker(head_xyz, head_quat_xyzw, K, outside=False):
    """Project the four surveyed corners using the native head pose at acquisition."""
    y = -2.0 if outside else -.035
    corners = np.array([[1.093, y + dy, .075 + dz]
                        for dy, dz in [(-.04, -.04), (.04, -.04),
                                       (.04, .04), (-.04, .04)]])
    return project_corners(corners, head_xyz, head_quat_xyzw, K)


def rotation_matrix(head_quat_xyzw):
    quaternion = np.asarray(head_quat_xyzw, dtype=float)
    assert np.isfinite(quaternion).all() and np.linalg.norm(quaternion) > 0
    x, y, z, w = quaternion / np.linalg.norm(quaternion)
    rotation = np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])
    return rotation


def project_corners(corners, head_xyz, head_quat_xyzw, K):
    rotation = rotation_matrix(head_quat_xyzw)
    local = (corners - head_xyz) @ rotation - [.046, 0, 0]
    optical = np.column_stack((-local[:, 1], -local[:, 2], local[:, 0]))
    assert np.all(optical[:, 2] > 0), "fixture behind lens"
    homogeneous = optical @ np.asarray(K).reshape(3, 3).T
    return homogeneous[:, :2] / homogeneous[:, 2:]


def raster_masks(corners, shape):
    """Convex polygon versus unit cells using edge normals and the two grid axes."""
    rows, cols = np.ogrid[:shape[0], :shape[1]]
    u, v = cols + .5, rows + .5
    lo, hi = corners.min(axis=0), corners.max(axis=0)
    outer = ((u + .5 >= lo[0]) & (u - .5 <= hi[0])
             & (v + .5 >= lo[1]) & (v - .5 <= hi[1]))
    inner = outer.copy()
    center = corners.mean(axis=0)
    for start, end in zip(corners, np.roll(corners, -1, axis=0)):
        dx, dy = end - start
        inward = np.sign(dx*(center[1] - start[1]) - dy*(center[0] - start[0]))
        distance = inward * (dx*(v - start[1]) - dy*(u - start[0]))
        extent = (abs(dx) + abs(dy)) / 2
        outer &= distance >= -extent
        inner &= distance >= extent
    return inner, outer


def _extrema(mask):
    rows, cols = np.nonzero(mask)
    return (np.array([cols.min(), rows.min()]) + .5,
            np.array([cols.max(), rows.max()]) + .5)


def _assert_connected(mask):
    remaining = set(zip(*np.nonzero(mask)))
    assert remaining, "missing marker"
    pending = deque([remaining.pop()])
    while pending:
        r, c = pending.pop()
        for other in ((r-1,c), (r+1,c), (r,c-1), (r,c+1)):
            if other in remaining:
                remaining.remove(other)
                pending.append(other)
    assert not remaining, "ambiguous components"


def assess_frame(rgb, head_xyz, head_quat_xyzw, K, outside=False):
    """Return JSON-compatible observations on success and a diagnostic on failure."""
    assert isinstance(rgb, np.ndarray) and rgb.shape == (480, 640, 3), "missing RGB frame"
    assert rgb.dtype == np.uint8, "expected rgb8"
    red = rgb[:, :, 0] > np.maximum(rgb[:, :, 1], rgb[:, :, 2])
    corners = project_marker(head_xyz, head_quat_xyzw, K, outside)
    inner, outer = raster_masks(corners, red.shape)
    record = {"projected_corners": corners.tolist(), "red_pixels": int(red.sum())}
    if outside:
        assert not outer.any(), "negative fixture intersects the viewport"
        assert not red.any(), "unexpected red marker in negative scene"
        return record

    record.update(measure_mask(red, corners, inner, outer))
    return record


def measure_mask(red, corners, inner, outer):
    record = {}
    assert np.all(corners >= 0) and np.all(corners <= [640, 480]), "clipped fixture"
    assert inner.any(), "no fully covered marker pixels"
    _assert_connected(red)
    missing = int((inner & ~red).sum())
    spilled = int((red & ~outer).sum())
    assert missing == 0 and spilled == 0, (
        f"projected marker mismatch: missing {missing} interior cells, "
        f"{spilled} exterior cells; projected {corners.tolist()}, observed {_extrema(red)}"
    )
    min_i, max_i = _extrema(inner)
    min_o, max_o = _extrema(outer)
    lower = (min_o + max_i) / 2
    upper = (min_i + max_o) / 2
    observed = np.mean(_extrema(red), axis=0)
    assert np.all((lower <= observed) & (observed <= upper)), "marker midpoint outside bounds"
    record.update(height=float(_extrema(red)[1][1] - _extrema(red)[0][1] + 1),
                  height_bounds=[float(max_i[1] - min_i[1] + 1), float(max_o[1] - min_o[1] + 1)],
                  center=observed.tolist(), intervals=np.column_stack((lower, upper)).tolist(),
                  predicted_center=((corners.min(axis=0) + corners.max(axis=0)) / 2).tolist())
    return record


def check_motion(neutral, up, returned):
    neutral_bounds = np.asarray(neutral["intervals"])
    return_bounds = np.asarray(returned["intervals"])
    assert neutral_bounds[1, 1] < up["intervals"][1][0], "up/neutral row bounds overlap"
    assert up["center"][1] > neutral["center"][1], "upward pitch must move marker down"
    displacement = np.subtract(returned["center"], neutral["center"])
    lower = return_bounds[:, 0] - neutral_bounds[:, 1]
    upper = return_bounds[:, 1] - neutral_bounds[:, 0]
    assert np.all((lower <= displacement) & (displacement <= upper)), "neutral return mismatch"
    return displacement.tolist()
