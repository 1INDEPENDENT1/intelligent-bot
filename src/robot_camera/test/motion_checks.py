"""Checks on native timelines and public drive evidence."""
import math

import numpy as np


STEP = 1_000_000
WINDOW = 2_000_000_000


def check_step(previous, current):
    iteration, stamp = previous
    assert current == (iteration + 1, stamp + STEP), f"pose gap: {previous} -> {current}"


def continuity(headers, period):
    assert len(headers) >= 2, "incomplete camera timeline"
    for (seq, stamp), (next_seq, after) in zip(headers, headers[1:]):
        assert next_seq == seq + 1 and after > stamp, f"camera gap after {seq} at {stamp}"
        assert after // period <= stamp // period + 1, f"empty camera period: {stamp} -> {after}"


def yaw_trace(angles):
    unwrapped = np.unwrap(angles)
    return unwrapped - unwrapped[0]


def crossing(yaw, target):
    angles = np.asarray(yaw)
    hits = np.flatnonzero((angles[:-1] < target) & (angles[1:] >= target))
    return int(hits[0]+1) if hits.size else None


def bracket(headers, before, after, exact):
    for i, (seq, stamp) in enumerate(headers):
        if stamp < after:
            continue
        if exact and stamp == after:
            return [stamp]
        assert i > 0, f"missing prior image at {after}"
        previous, left = headers[i-1]
        assert previous + 1 == seq and left <= before, f"invalid bracket at {after}"
        return [left, stamp]
    raise AssertionError(f"missing following image at {after}")


def shift(first, last, axis):
    assert first["intervals"][axis][1] < last["intervals"][axis][0], "overlapping shift"
    assert first["center"][axis] < last["center"][axis], "reversed shift"


def short_turn(first, last, yaw, sign, drift):
    assert sign * yaw > drift, f"turn {yaw} below signed threshold {sign * drift}"
    if sign < 0:
        first, last = last, first
    shift(first, last, 0)


def bounds(rows):
    assert len(rows) == WINDOW // STEP + 1
    assert np.all(np.diff(rows[:, 0]) == STEP), "incomplete rest window"
    xy = rows[:, 1:3]
    yaw = yaw_trace(rows[:, 3])
    values = [np.linalg.norm(xy - xy[0], axis=1).max(), abs(yaw).max(),
              np.linalg.norm(np.diff(xy, axis=0), axis=1).max() * 1e9/STEP,
              abs(np.diff(yaw)).max() * 1e9/STEP]
    return np.maximum(values, 32 * np.finfo(float).eps)


def settled(rows, idle):
    size = WINDOW // STEP
    for start in range(0, 6 * size, size):
        if len(rows) <= start + size:
            return None
        observed = bounds(rows[start:start+size+1])
        if np.all(observed <= idle):
            return int(rows[start+size, 0])
    raise AssertionError(f"coast exceeded budget: {observed} > {idle}")


def check_command(previous, state, commands):
    from robot_drive.msg import TrackDriveState as State
    from motion_scene import LIFETIME

    assert state["epoch"] == previous["epoch"] and state["step"] > previous["step"]
    assert state["rejected_count"] == 0, "command rejected"
    delta = state["accepted_count"] - previous["accepted_count"]
    assert delta in (0, 1), f"missing acceptance at {state}"
    if delta:
        index = state["accepted_count"] - 1
        assert index < len(commands), f"unpublished acceptance at step {state['step']}"
        sent_after, direction = commands[index]
        reason = State.ACTIVE if direction else State.EXPLICIT_STOP
        assert (state["direction"] == direction and state["state_reason"] == reason
                and state["accepted_at"] >= sent_after), (
            f"expected published direction {direction} after {sent_after}, got {state}")
    if delta == 0:
        for key in ("accepted_at", "expires_at", "direction", "state_reason"):
            assert state[key] == previous[key], f"unexpected drive transition: {state}"
    elif previous["state_reason"] == State.ACTIVE:
        assert previous["accepted_at"] <= state["accepted_at"] <= previous["expires_at"], (
            f"late acceptance: {previous} -> {state}")
    assert state["accepted_at"] <= state["stamp"]
    if state["state_reason"] == State.ACTIVE:
        assert state["deadline_active"] and state["expires_at"] == state["accepted_at"] + LIFETIME
        assert state["stamp"] < state["expires_at"]
    else:
        assert state["state_reason"] in (State.STARTUP, State.EXPLICIT_STOP)
        assert not state["deadline_active"] and state["direction"] == 0


def resting(rows, idle):
    return np.all(bounds(rows) <= idle)


def pitch_order(level, up, down, returned):
    from camera_geometry import check_motion
    check_motion(level, up, returned)
    shift(down, level, 1)


def clearance(extents):
    from motion_scene import RADIUS
    values = RADIUS - np.asarray(extents)
    i = int(values.argmin())
    assert values[i] > 0, f"clearance {values[i]} at approach step {i}"
    return float(values[i]), i


def approach(first, last, travel, drift, far, near):
    assert travel > drift, f"forward travel {travel} within drift {drift}"
    assert near < far, f"range increased from {far} to {near}"
    assert last["height_bounds"][0] > first["height_bounds"][1], "height intervals overlap"
    assert last["height"] > first["height"], "no growth"
