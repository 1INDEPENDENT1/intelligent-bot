import math

import numpy as np
import pytest

from camera_geometry import assess_frame, check_motion, project_marker, raster_masks


K = [320 * math.sqrt(3), 0, 320, 0, 320 * math.sqrt(3), 240, 0, 0, 1]
HEAD = (.047, 0, .075)
LEVEL = (0, 0, 0, 1)


def pitch(degrees):
    half = math.radians(-degrees) / 2
    return (0, math.sin(half), 0, math.cos(half))


def neutral_image():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    # Independent one-metre fixture: edges u=317.23..361.57, v=217.83..262.17.
    image[218:262, 317:362, 0] = 220
    return image


def test_neutral_marker_center_uses_viewport_pixel_centers():
    record = assess_frame(neutral_image(), HEAD, LEVEL, K)
    assert record["center"] == [339.5, 240]
    assert record["intervals"][0][0] <= 339.5 <= record["intervals"][0][1]


def test_projection_has_positive_depth_and_right_handed_optical_axes():
    corners = project_marker(HEAD, LEVEL, K)
    assert np.min(corners[:, 0]) == pytest.approx(320 - K[0] * .005)
    assert np.max(corners[:, 0]) == pytest.approx(320 + K[0] * .075)
    assert np.min(corners[:, 1]) == pytest.approx(240 - K[4] * .04)


def test_raster_includes_edge_cells_but_excludes_diagonally_separated_cell():
    q = np.array([[2, .5], [3.5, 2], [2, 3.5], [.5, 2]])
    inner, outer = raster_masks(q, (4, 4))
    assert not outer[0, 0]
    assert outer[0, 1]
    assert not inner[0, 1]


@pytest.mark.parametrize("flaw", ["missing", "extra", "hole", "mirrored"])
def test_positive_fixture_rejects_bad_detections(flaw):
    image = neutral_image()
    if flaw == "missing":
        image[:] = 0
    elif flaw == "extra":
        image[20, 20, 0] = 200
    elif flaw == "hole":
        image[240, 339, 0] = 0
    else:
        image = image[:, ::-1]
    with pytest.raises(AssertionError):
        assess_frame(image, HEAD, LEVEL, K)


def test_clipped_fixture_is_rejected():
    with pytest.raises(AssertionError, match="clipped"):
        assess_frame(neutral_image(), HEAD, pitch(24), K)


def test_outside_fixture_requires_a_real_frame_with_no_marker():
    blank = np.zeros((480, 640, 3), dtype=np.uint8)
    assert assess_frame(blank, HEAD, LEVEL, K, outside=True)["red_pixels"] == 0
    for invalid in [None, neutral_image()]:
        with pytest.raises(AssertionError):
            assess_frame(invalid, HEAD, LEVEL, K, outside=True)


def test_frozen_frame_fails_at_positive_pitch():
    with pytest.raises(AssertionError):
        assess_frame(neutral_image(), HEAD, pitch(15), K)


def test_return_interval_accounts_for_residual_pose_and_detects_horizontal_error():
    neutral = {"center": [339, 240], "intervals": [[338, 340], [239, 241]]}
    up = {"center": [340, 396], "intervals": [[339, 341], [395, 397]]}
    returned = {"center": [340, 239], "intervals": [[339, 341], [238, 240]]}
    check_motion(neutral, up, returned)
    with pytest.raises(AssertionError):
        check_motion(neutral, up, dict(returned, center=[345, 239]))
    with pytest.raises(AssertionError):
        check_motion(neutral, neutral, returned)
