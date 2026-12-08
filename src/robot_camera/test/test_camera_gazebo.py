"""Acceptance through the installed launch and the pixels actually received."""
import json
import math

from camera_geometry import check_motion


def test_known_pose_sampling(camera):
    run = camera(known_pose=True)
    run.reference_capture()


def test_advancing_rgb_calibration_and_mount(camera):
    run = camera()
    first = run.next_frame()
    second = run.next_frame(after=first)
    assert second > first
    for label, stamp in (("first", first), ("second", second)):
        run.save_capture(label, stamp)


def test_level_marker(camera):
    camera().observe_phase("level", 0.)


def test_pitch_up_then_return(camera):
    run = camera()
    level = run.observe_phase("neutral-start", 0.)
    raised = run.observe_phase("up", math.pi/12)
    returned = run.observe_phase("neutral-return", 0.)
    displacement = check_motion(level, raised, returned)
    evidence = {"upward_view_row_shift": raised["center"][1] - level["center"][1],
                "return_displacement": displacement}
    (run.directory / "motion.json").write_text(json.dumps(evidence, indent=2))


def test_outside_is_a_fresh_image(camera):
    camera(outside=True).observe_phase("outside", 0.)
