"""Collect an uninterrupted simulation and evaluate its camera checkpoints."""
from contextlib import contextmanager
import json
import math
import time

import numpy as np
from std_msgs.msg import Float64
from robot_drive.msg import TrackCommand as Command, TrackDriveState as State
from rclpy.qos import qos_profile_sensor_data

from camera_observer import CameraRun, FramePairs, stamp_ns, wait_until
import motion_checks as checks
from motion_geometry import identify, measure, projection


class UniquePairs(FramePairs):
    def add(self, kind, message):
        assert stamp_ns(message) != self.last_stamp.get(kind), f"duplicate {kind} stamp"
        super().add(kind, message)


def xyz(row, link):
    return [float(row[link + "_" + axis]) for axis in "xyz"]


def quat(row, link):
    return [float(row[link + "_q" + axis]) for axis in "xyzw"]


class MotionRun(CameraRun):
    def __init__(self, node, executor, process, directory, bridge, period):
        super().__init__(node, executor, process, directory, False, False)
        self.pairs = UniquePairs()
        self.trace.pairs = self.pairs
        self.drive = node.create_publisher(Command, "/track_drive/command", 10)
        self.states = []
        self.direction = Command.STOP
        self.next_send = 0.
        self.commands = []
        self.reported_targets = []
        self.yaw = []
        node.create_subscription(State, "/track_drive/state", self.on_state, qos_profile_sensor_data)
        self.bridge = bridge
        self.period = period
        self.rows = {}
        self.poses = []
        self.images = {}
        self.previous_step = None
        self.last_poll = 0.
        self.report = {"checkpoints": {}, "completed": [], "status": "incomplete"}

    def close(self):
        if self.drive.get_subscription_count():
            self.publish_drive(Command.STOP)
        self.report["commands"] = self.commands
        self.report["head_targets"] = self.reported_targets
        self.write_report()
        with (self.directory / "states.jsonl").open("w") as stream:
            for state in self.states:
                stream.write(json.dumps(state) + "\n")

    def write_report(self):
        (self.directory / "run.json").write_text(json.dumps(self.report, indent=2))

    @contextmanager
    def phase(self, name):
        self.report["phase"] = name
        try:
            yield
        except Exception as error:
            self.report.update(status="failed", reason=str(error))
            raise
        else:
            self.report["completed"].append(name)
        finally:
            self.write_report()

    def poll(self):
        if not self.trace.path.exists():
            return
        for row in self.trace.read_available():
            stamp = int(row["sim_ns"])
            step = int(row["iteration"]), stamp
            if self.previous_step:
                checks.check_step(self.previous_step, step)
            self.previous_step = step
            self.rows[stamp] = row
            x, y, z, w = quat(row, "body")
            yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
            if self.poses:
                delta = yaw - self.poses[-1][3]
                self.yaw.append(self.yaw[-1] + math.atan2(math.sin(delta), math.cos(delta)))
            else:
                self.yaw.append(0.)
            self.poses.append((stamp, *xyz(row, "body")[:2], yaw))
        self.images.update(self.pairs.ready)
        self.pairs.ready.clear()

    def spin(self, timeout_sec):
        assert self.bridge.poll() is None, "camera bridge exited"
        super().spin(timeout_sec)
        now = time.monotonic()
        if self.direction and now >= self.next_send:
            self.publish_drive(self.direction)
        if now - self.last_poll >= .005:
            self.poll()
            self.last_poll = now

    def wait(self, name, predicate):
        self.report["waiting_for"] = name
        result = wait_until(predicate, self.spin, f"missing {name}: {self.directory}")
        self.report.pop("waiting_for")
        return result

    def observe(self, label, stamp, expected="A", target=0.):
        entry = {"expected": expected, "capture_ns": stamp, "target": target,
                 "action": self.report["phase"]}
        self.report["checkpoints"][label] = entry
        entry["status"] = "pending"
        try:
            row = self.rows[stamp]
            entry["pose"] = row
            assert abs(float(row["pitch"]) - target) <= math.pi/90, f"{label} pitch"
            assert stamp in self.images, f"missing public capture {label} at {stamp}"
            self.pairs.ready[stamp] = self.images[stamp]
            rgb, info, metadata = self.save_capture(label, stamp)
            self.pairs.ready.pop(stamp)
            entry.update(metadata)
            entry["observed"] = identify(rgb)[0]
            corners = projection(expected, xyz(row, "head"), quat(row, "head"), info.k)
            entry["projected_corners"] = corners.tolist()
            result = measure(rgb, expected, corners)
            entry.update(result, status="passed")
        except Exception as error:
            entry.update(status="failed", reason=str(error))
            raise AssertionError(f"{label} at {stamp}: {error}") from error
        return entry

    def headers(self):
        with (self.directory / "images.csv").open() as stream:
            return [(int(seq), int(ns)) for line in stream if line.endswith("\n")
                    for seq, ns in [line.split(",")]]

    def finish(self, phases):
        assert self.report["completed"] == phases, "incomplete scenario"
        with self.phase("continuity"):
            self.validate_timeline()
        self.report["status"] = "observations passed"
        self.write_report()

    def validate_timeline(self):
        stamps = [item["capture_ns"] for item in self.report["checkpoints"].values()]
        first, last = min(stamps), max(stamps)
        headers = [item for item in self.headers() if first <= item[1] <= last]
        checks.continuity(headers, self.period)
        assert set(stamps) <= {stamp for _, stamp in headers}, "unmatched capture"
        self.report.update(camera_span=[first, last], captures=len(headers),
                           period_ns=self.period)
        self.write_report()

    def on_state(self, msg):
        state = dict(step=msg.step, stamp=stamp_ns(msg), epoch=msg.epoch,
                     state_reason=msg.state_reason, direction=msg.direction,
                     accepted_count=msg.accepted_count, rejected_count=msg.rejected_count,
                     accepted_at=msg.accepted_at.sec*10**9 + msg.accepted_at.nanosec,
                     deadline_active=msg.deadline_active,
                     expires_at=msg.expires_at.sec*10**9 + msg.expires_at.nanosec,
                     feedback=msg.front_feedback_ready and all(msg.front_speed_valid)
                     and msg.chassis_state_valid, torque=msg.motor_torque_nm.tolist())
        self.states.append(state)
        if len(self.states) == 1:
            assert state["accepted_count"] == 0 and state["state_reason"] == State.STARTUP
        else:
            previous = self.states[-2]
            try:
                checks.check_command(previous, state, self.commands)
            except AssertionError as error:
                raise AssertionError(f"drive at step {msg.step}, {state['stamp']} ns: {error}") from error
            if state["step"] > previous["step"] + 1:
                self.report.setdefault("state_gaps", []).append([previous["step"], state["step"]])
        if state["state_reason"] == State.ACTIVE:
            assert state["feedback"], "invalid drive feedback"
        if state["state_reason"] == State.EXPLICIT_STOP:
            assert not any(state["torque"]), "powered after STOP"

    def publish_drive(self, direction):
        self.direction = direction
        self.drive.publish(Command(direction=direction, drive=.5 if direction else 0.))
        self.next_send = time.monotonic() + .05
        stamp = self.previous_step[1] if self.previous_step else 0
        self.commands.append([stamp, direction])

    def command(self, direction):
        self.publish_drive(direction)
        requested = len(self.commands)
        reason = State.ACTIVE if direction else State.EXPLICIT_STOP

        def accepted():
            state = self.states[-1]
            return (state["accepted_count"] >= requested and state["direction"] == direction
                    and state["state_reason"] == reason and state["accepted_at"])

        return self.wait(f"drive acceptance {direction}", accepted)

    def ready(self):
        with self.phase("ready"):
            self.wait("discovery", lambda: self.target.get_subscription_count()
                      and self.drive.get_subscription_count() and self.states
                      and self.states[-1]["feedback"] and self.poses and self.images)
            assert self.states[-1]["state_reason"] == State.STARTUP
            n = checks.WINDOW // checks.STEP
            self.wait("neutral reference", lambda: len(self.poses) > 2*n)
            self.idle = checks.bounds(np.array(self.poses[n:2*n+1]))
            self.report["idle_limits"] = self.idle.tolist()
            self.wait("native images", lambda: (self.directory / "images.csv").exists()
                      and self.headers())
            start = self.rest_view(self.poses[2*n][0])
            self.origin = self.yaw[self.index(start)]

    def index(self, stamp):
        return (stamp - self.poses[0][0]) // checks.STEP

    def rest_view(self, after):
        size = checks.WINDOW // checks.STEP
        tried = set()

        def rested():
            for stamp in sorted(self.images):
                if stamp < after or stamp in tried or stamp not in self.rows:
                    continue
                tried.add(stamp)
                end = self.index(stamp)
                actual = checks.bounds(np.array(self.poses[end-size:end+1]))
                if np.all(actual <= self.idle):
                    return stamp
        return self.wait("resting view", rested)

    def stop(self):
        stamp = self.command(Command.STOP)
        start = self.index(stamp)
        window = checks.WINDOW // checks.STEP
        end = None
        for i in range(1, 7):
            self.wait(f"coast window {i}", lambda: len(self.poses) > start + i*window)
            end = checks.settled(np.array(self.poses[start:start+i*window+1]), self.idle)
            if end:
                break
        stamp = self.rest_view(end)
        index = self.index(stamp)
        window_rows = np.array(self.poses[index-window:index+1])
        self.report.setdefault("stops", []).append({
            "rest_window_end_ns": end, "capture_ns": stamp,
            "rest": checks.bounds(window_rows).tolist()})
        return stamp

    def circuit(self):
        with self.phase("circuit"):
            start = self.rest_view(self.poses[-1][0])
            self.command(Command.RIGHT)
            self.wait("right turn", lambda: self.yaw[-1] - self.origin <= -math.pi/18)
            self.command(Command.LEFT)
            self.wait("heading recovery", lambda: self.yaw[-1] >= self.origin)
            recovery = len(self.poses)-1
            targets = np.arange(1, 5) * math.pi/2
            for angle in targets:
                self.wait(f"heading {angle}", lambda: self.yaw[-1] - self.origin >= angle)
            self.stop()
            self.check_turns(start, recovery, targets)

    def check_turns(self, start, recovery, targets):
        relative = np.asarray(self.yaw) - self.origin
        yaw = {ns: relative[self.index(ns)] for ns in self.images
               if start <= ns <= self.poses[-1][0]}
        right_views = [ns for ns in yaw if self.index(ns) <= recovery]
        left_views = [ns for ns in yaw if self.index(ns) >= recovery]
        assert right_views and left_views, f"missing short-turn views around {self.poses[recovery][0]}"
        right = min(right_views, key=yaw.get)
        recovered = min(left_views)
        initial = self.observe("start", start)
        side = self.observe("right", right)
        front = self.observe("recovered", recovered)
        checks.short_turn(initial, side, yaw[right]-yaw[start], -1, self.idle[1])
        checks.short_turn(side, front, yaw[recovered]-yaw[right], 1, self.idle[1])
        headers = self.headers()
        for angle, name in zip(targets, "BCDA"):
            i = checks.crossing(relative[recovery:], angle) + recovery
            before, after = self.poses[i-1][0], self.poses[i][0]
            stamps = checks.bracket(headers, before, after, relative[i] == angle)
            for j, stamp in enumerate(stamps):
                view = self.observe(f"{round(math.degrees(angle))}-{j}", stamp, name)
                view.update(crossing=[before, after], angle=float(angle),
                            measured_yaw=relative[i-1:i+1].tolist())

    def pitch(self):
        with self.phase("pitch"):
            assert self.states[-1]["accepted_count"] == 0
            views = [self.pitch_view(label, math.radians(degrees)) for label, degrees in
                     (("neutral", 0), ("up", 15), ("down", -15), ("return", 0))]
            checks.pitch_order(*views)
            assert self.states[-1]["accepted_count"] == 0, "drive active during pitch"

    def send_pitch(self, target):
        self.target.publish(Float64(data=target))
        self.reported_targets.append([self.previous_step, target])

    def pitch_view(self, label, target):
        from camera_observer import Hold
        hold = Hold(target)
        self.poll()
        initial = float(self.rows[self.poses[-1][0]]["pitch"])
        # Approach through the commanded angle before holding it. This releases
        # residual actuator effort that otherwise causes periodic chassis creep.
        direction = math.copysign(1., target - initial)
        approaching = abs(target - initial) > math.pi/90
        self.send_pitch(target + direction * math.pi/90 if approaching else target)
        cursor = len(self.poses)
        eligible = {}

        def match():
            nonlocal cursor, approaching
            if approaching:
                measured = float(self.rows[self.poses[-1][0]]["pitch"])
                if direction * (measured - target) < 0:
                    return None
                self.send_pitch(target)
                cursor = len(self.poses)
                approaching = False
            while cursor < len(self.poses):
                stamp = self.poses[cursor][0]
                row = self.rows[stamp]
                cursor += 1
                end = hold.observe(int(row["iteration"]), stamp, float(row["pitch"]))
                if end is not None:
                    eligible[stamp] = end
            for stamp in sorted(self.images.keys() & eligible.keys()):
                i = self.index(stamp)
                rows = np.array(self.poses[i-checks.WINDOW//checks.STEP:i+1])
                if checks.resting(rows, self.idle):
                    return stamp, checks.bounds(rows).tolist()
                del eligible[stamp]

        stamp, rest = self.wait(f"{label} settled head and chassis", match)
        view = self.observe(label, stamp, target=target)
        view.update(hold_end=eligible[stamp], rest=rest, limits=self.idle.tolist())
        return view

    def approach(self):
        from motion_geometry import forward_extents, optical_range
        with self.phase("approach"):
            start = self.rest_view(self.poses[-1][0])
            first = self.observe("far", start)
            _, x, y, yaw = self.poses[self.index(start)]

            def travel(stamp):
                _, end_x, end_y, _ = self.poses[self.index(stamp)]
                return (end_x - x)*math.cos(yaw) + (end_y - y)*math.sin(yaw)

            self.command(Command.FORWARD)
            self.wait("forward travel", lambda: travel(self.poses[-1][0]) >= .25)
            end = self.stop()
            last = self.observe("near", end)
            stamps = range(start, end + checks.STEP, checks.STEP)
            extents = forward_extents(self.directory / "combined.urdf",
                                      [self.rows[stamp] for stamp in stamps])
            minimum, index = checks.clearance(extents)
            far, near = optical_range(self.rows[start]), optical_range(self.rows[end])
            self.report["approach"] = dict(minimum_clearance=minimum, minimum_ns=stamps[index],
                                           travel=travel(end), ranges=[far, near])
            checks.approach(first, last, travel(end), self.idle[0], far, near)
