"""Fixture and synthetic verdict tests, independent of the renderer."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest


def test_single_robot_and_survey(tmp_path):
    from motion_scene import build_scene
    source = Path(get_package_share_directory("robot_description")) / "urdf/robot.urdf"
    before = source.read_bytes()
    build_scene(tmp_path)
    assert source.read_bytes() == before
    model = ET.parse(tmp_path / "combined.urdf")
    for side in ("left", "right"):
        for role in ("front_sprocket", "rear_roller"):
            assert model.find(f"joint[@name='{side}_{role}_joint']") is not None
    for plugin in ("robot_drive::DriveSystem", "gz::sim::systems::JointPositionController"):
        assert len(model.findall(f".//plugin[@name='{plugin}']")) == 1
    cameras = model.findall(".//sensor[@type='camera']")
    assert len(cameras) == 1
    assert cameras[0].findtext("camera/image/width") == "640"
    world = ET.parse(tmp_path / "scene.sdf")
    assert len(world.findall(".//plugin[@name='gz::sim::systems::Sensors']")) == 1
    for name, xy in zip("ABCD", [(1.093, 0), (0, 1.093), (-1.093, 0), (0, -1.093)]):
        panel = world.find(f"world/model[@name='{name}']")
        assert panel.findtext("static") == "true"
        assert np.allclose(np.fromstring(panel.findtext("pose"), sep=" ")[:3], (*xy, .075))


@pytest.mark.parametrize("name,color", zip("ABCD", [(255, 0, 0), (0, 255, 0),
                                                      (0, 0, 255), (255, 0, 255)]))
def test_visible_identity_and_height(name, color):
    from motion_geometry import identify, measure
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    rgb[218:262, 298:342] = color
    assert identify(rgb)[0] == name
    corners = np.array([[298, 218], [342, 218], [342, 262], [298, 262]])
    result = measure(rgb, name, corners)
    assert result["height"] == 44
    assert result["center"] == [320, 240]


@pytest.mark.parametrize("fault", ["absent", "ambiguous", "clipped", "hole", "wrong"])
def test_bad_landmark(fault):
    from motion_geometry import measure
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    corners = np.array([[298, 218], [342, 218], [342, 262], [298, 262]])
    if fault != "absent":
        rgb[218:262, 298:342, 0] = 255
    if fault == "ambiguous":
        rgb[9, 9, 0] = 255
    if fault == "hole":
        rgb[240, 320] = 0
    if fault == "clipped":
        corners[0, 0] = -1
    with pytest.raises(AssertionError):
        measure(rgb, "B" if fault == "wrong" else "A", corners)


def test_native_capture_periods_and_sequence():
    from motion_checks import continuity
    continuity([(1, 0), (2, 100), (3, 200)], 100)
    for bad in ([(1, 0), (3, 100)], [(1, 0), (2, 200)], [(1, 100), (2, 100)],
                [(1, 100), (2, 0)], [], [(1, 0)]):
        with pytest.raises(AssertionError):
            continuity(bad, 100)


def test_pose_gap_and_epoch():
    from motion_checks import check_step
    check_step((1, 0), (2, 1000000))
    for step in ((3, 1000000), (2, 2000000), (1, 0)):
        with pytest.raises(AssertionError):
            check_step((1, 0), step)


def test_duplicate_message_is_rejected():
    from motion_run import UniquePairs
    from sensor_msgs.msg import Image
    pairs = UniquePairs()
    pairs.add("image", Image())
    with pytest.raises(AssertionError):
        pairs.add("image", Image())


def test_independent_deadlines_and_cancellation(monkeypatch, tmp_path):
    import camera_observer as observer
    clock = iter([0, 59, 59, 118, 119, 179, 180, 181])
    monkeypatch.setattr(observer.time, "monotonic", lambda: next(clock))
    for _ in range(2):
        assert observer.wait_until(lambda: True, None)
    with pytest.raises(AssertionError, match="missing"):
        observer.wait_until(lambda: False, None)
    monkeypatch.setenv("ROBOT_DESCRIPTION_TEST_CANCEL_FILE", str(tmp_path))
    with pytest.raises(RuntimeError, match="interrupted"):
        observer.wait_until(lambda: False, None)


def test_incomplete_run_fails_before_success():
    from types import SimpleNamespace
    from motion_run import MotionRun
    run = SimpleNamespace(report={"completed": ["pitch"]})
    with pytest.raises(AssertionError, match="incomplete"):
        MotionRun.finish(run, ["pitch", "circuit", "approach"])


def test_cleanup_after_failure(tmp_path):
    import os
    from conftest import process_group, live_members
    with pytest.raises(AssertionError, match="fixture failure"):
        with process_group(["sleep", "60"], os.environ, tmp_path / "process.log") as process:
            raise AssertionError("fixture failure")
    assert not live_members(process.pid)


def test_turns_unwrap_and_require_every_crossing():
    from motion_checks import yaw_trace, crossing
    yaw = yaw_trace(np.radians([0, -10, 4, 95, 173, -175, -89, 1]))
    assert np.degrees(yaw) == pytest.approx([0, -10, 4, 95, 173, 185, 271, 361])
    assert [crossing(yaw, target) for target in np.radians([90, 180, 270, 360])] == [3, 5, 6, 7]
    assert crossing([0., 1.], 1.) == 1
    assert crossing([0., 0.], 1.) is None


def test_crossing_needs_adjacent_images_or_exact_hit():
    from motion_checks import bracket
    assert bracket([(1, 0), (2, 100)], 50, 51, False) == [0, 100]
    assert bracket([(2, 100)], 99, 100, True) == [100]
    for headers in ([(1, 0), (3, 100)], [(1, 100)], [(1, 0)]):
        with pytest.raises(AssertionError):
            bracket(headers, 50, 51, False)


def test_horizontal_shift_requires_signed_yaw_and_disjoint_intervals():
    from motion_checks import short_turn
    a = {"intervals": [[1, 3]], "center": [2]}
    b = {"intervals": [[4, 6]], "center": [5]}
    short_turn(a, b, .1, 1, .01)
    short_turn(b, a, -.1, -1, .01)
    for first, last, yaw in [(a, b, -.1), (a, a, .1), (b, a, .1), (a, b, .01)]:
        with pytest.raises(AssertionError):
            short_turn(first, last, yaw, 1, .01)


def test_rest_window_and_coast_budget():
    from motion_checks import bounds, settled, WINDOW, STEP
    rows = np.zeros((12001, 4))
    rows[:, 0] = np.arange(len(rows)) * STEP
    idle = bounds(rows[:2001])
    assert settled(rows, idle) == WINDOW
    rows[:, 1] = rows[:, 0] / 1e9
    with pytest.raises(AssertionError, match="coast"):
        settled(rows, idle)


@pytest.mark.parametrize("count,accepted,stop,ok", [
    (1, 0, False, True), (2, 250, False, True), (2, 250, True, True),
    (2, 251, False, False), (3, 200, False, False), (2, 251, True, False)])
def test_acceptance_chain_across_lost_state_samples(count, accepted, stop, ok):
    from motion_checks import check_command
    from robot_drive.msg import TrackDriveState as State
    before = dict(step=1, epoch=0, accepted_count=1, accepted_at=0,
                  expires_at=250000000, state_reason=State.ACTIVE, direction=4)
    state = dict(before, step=251 if count > 1 else 12, accepted_count=count,
                 accepted_at=accepted*1000000, expires_at=(accepted+250)*1000000,
                 rejected_count=0, stamp=accepted*1000000, deadline_active=True,
                 direction=3 if count > 1 else 4)
    if stop:
        state.update(direction=0, state_reason=State.EXPLICIT_STOP, deadline_active=False)
    commands = [(0, 4), (0, 0 if stop else 3)]
    if ok:
        check_command(before, state, commands)
    else:
        with pytest.raises(AssertionError):
            check_command(before, state, commands)


@pytest.mark.parametrize("down,ok", [(80, True), (99, False), (120, False)])
def test_pitch_order_and_return(down, ok):
    from motion_checks import pitch_order

    def view(row):
        return {"center": [320, row], "intervals": [[319, 321], [row-1, row+1]]}

    if ok:
        pitch_order(view(100), view(120), view(down), view(102))
    else:
        with pytest.raises(AssertionError):
            pitch_order(view(100), view(120), view(down), view(102))


def test_pitch_view_needs_stationary_body_and_contiguous_hold():
    from motion_checks import resting, bounds, STEP
    rows = np.zeros((2001, 4))
    rows[:, 0] = np.arange(len(rows))*STEP
    limits = bounds(rows)
    assert resting(rows, limits)
    rows[-1, 1] = .01
    assert not resting(rows, limits)
    with pytest.raises(AssertionError):
        resting(rows[:-1], limits)


@pytest.mark.parametrize("travel,near,height,valid", [
    (.25, .75, 58, True), (-.25, .75, 58, False), (.25, 1.1, 58, False),
    (.25, .75, 45, False), (0., .75, 58, False)])
def test_approach_requires_all_three_measures(travel, near, height, valid):
    from motion_checks import approach
    first = {"height_bounds": [43, 45], "height": 44}
    last = {"height_bounds": [height, height+2], "height": height+1}
    if valid:
        approach(first, last, travel, 0., 1., near)
    else:
        with pytest.raises(AssertionError):
            approach(first, last, travel, 0., 1., near)


@pytest.mark.parametrize("peak", [1.092, 1.093, 1.094])
def test_clearance_checks_every_step_including_coast(peak):
    from motion_checks import clearance
    if peak < 1.093:
        assert clearance([.1, peak, .9])[0] == pytest.approx(.001)
    else:
        with pytest.raises(AssertionError):
            clearance([.1, peak, .9])


def test_replaced_drive_epoch():
    from motion_checks import check_command
    with pytest.raises(AssertionError):
        check_command({"epoch": 1}, {"epoch": 2}, [])


@pytest.mark.parametrize("direction,reason,stamp", [(0, 2, 200), (4, 1, 200), (3, 1, 100)])
def test_renewal_must_match_published_command(direction, reason, stamp):
    from motion_checks import check_command
    from motion_scene import LIFETIME
    previous = dict(epoch=0, step=1, accepted_at=0, expires_at=LIFETIME,
                    accepted_count=1, direction=3, state_reason=1)
    state = dict(previous, step=3, stamp=201, rejected_count=0, accepted_count=2,
                 direction=direction, state_reason=reason, accepted_at=stamp,
                 expires_at=stamp + LIFETIME, deadline_active=bool(direction))
    with pytest.raises(AssertionError, match="published"):
        check_command(previous, state, [(0, 3), (150, 3)])


def test_failed_checkpoint_preserves_observed_identity_and_pose():
    from types import SimpleNamespace
    from motion_run import MotionRun
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    rgb[218:262, 298:342, 1] = 255
    info = SimpleNamespace(k=[554, 0, 320, 0, 554, 240, 0, 0, 1])
    row = dict(pitch=0., head_x=.047, head_y=0., head_z=.075,
               head_qx=0., head_qy=0., head_qz=0., head_qw=1.)
    run = SimpleNamespace(report={"phase": "pitch", "checkpoints": {}}, rows={10: row},
                          pairs=SimpleNamespace(ready={}), images={10: (rgb, info)},
                          save_capture=lambda label, stamp: (rgb, info, {}))
    with pytest.raises(AssertionError, match="expected A, saw B"):
        MotionRun.observe(run, "up", 10)
    entry = run.report["checkpoints"]["up"]
    assert entry["status"] == "failed"
    assert entry["observed"] == "B" and entry["pose"] == row
    assert "expected A" in entry["reason"]
