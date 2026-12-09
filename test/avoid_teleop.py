#!/usr/bin/env python3
"""Drive the Go2 from the keyboard through its built-in obstacle avoidance, to see how it behaves.

Velocity commands go to the robot's obstacles_avoid service instead of the sport service, so the
robot applies its own avoidance to them. The status line and the CSV log put the commanded velocity
next to the velocity measured from odometry: the difference is what the avoidance did.

Run on the PC wired to the Go2, in a real terminal, from the repository root:

    source scripts/env_go2.sh
    python3 test/avoid_teleop.py                # avoidance on
    python3 test/avoid_teleop.py --avoid-off    # same commands with avoidance off, for comparison
    python3 test/avoid_teleop.py --dry-run      # no robot needed; nothing is sent

Keys (hold to move; the robot stops when the key is released):

    w / s    forward / backward          space    stop now
    a / d    turn left / right           o        switch avoidance on/off
    q / e    step left / right           m        write a numbered marker into the log
    + / -    faster / slower             Ctrl+C   stop, hand control back, quit

Before starting: stop run_guide.sh and any other program that moves the robot, stand the robot up
in open space, and have someone hold the remote controller. While this script runs, the robot takes
velocity commands from the API (UseRemoteCommandFromApi), so whether the remote's sticks still work
is itself something to check first. A Move command stays in effect until the next one, so if this
PC or the cable dies mid-move the robot may keep walking: keep the speed low.

What to try (press m before each one so the log can be split afterwards):

    1. Stand still, send nothing, have a person walk up to the robot. Does it stay put?
    2. Hold w through a gap about 1 m wide. Does it pass, slow down, or stop?
    3. Hold w toward a box. Does it stop or go around? Does it keep its heading afterwards?
    4. Hold w while a person crosses in front. What does it do, and when does it move again?

The hints at the end of the status line (BLOCKED, DEFLECTED, MOVING_WITHOUT_COMMAND) are simple
thresholds on commanded versus measured velocity. Treat them as pointers into the log, not verdicts.
"""

import argparse
import csv
import json
import math
import os
import select
import signal
import sys
import termios
import time
import tty
from collections import deque
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

REPO = Path(__file__).resolve().parents[1]
PERCEPTION = REPO / "navigation/ros2_ws/src/go2_perception"
REQUEST_TOPIC = "/api/obstacles_avoid/request"
RESPONSE_TOPIC = "/api/obstacles_avoid/response"
# Same API ids and parameters as unitree_sdk2py/go2/obstacles_avoid.
SWITCH_SET, SWITCH_GET, MOVE, USE_API = 1001, 1002, 1003, 1004

# key -> (forward, left, turn-left) direction
KEYS = {"w": (1, 0, 0), "s": (-1, 0, 0), "q": (0, 1, 0), "e": (0, -1, 0), "a": (0, 0, 1), "d": (0, 0, -1)}
SPEED_RANGE = (0.05, 0.5)       # m/s, the same bounds as the navigation bridge
YAW_RANGE = (0.1, 0.8)          # rad/s
SEND_RATE = 10.0                # Move commands per second
SETTLE = 1.0                    # seconds a command must be held before a hint is given
LOG_FIELDS = ("t", "avoid", "cmd_fwd", "cmd_left", "cmd_turn", "real_fwd", "real_left", "real_turn",
              "x", "y", "yaw", "ahead_m", "left_m", "right_m", "hint", "event")


def command_for(key, speed, yaw_speed):
    """(forward m/s, left m/s, turn rad/s) for a movement key, or all zeros."""
    forward, left, turn = KEYS.get(key, (0, 0, 0))
    return forward * speed, left * speed, turn * yaw_speed


class Deadman:
    """The last movement key counts only while the terminal keeps repeating it."""

    def __init__(self, hold_timeout):
        self.hold_timeout = hold_timeout
        self.key, self.pressed = None, -math.inf

    def press(self, key, now):
        self.key, self.pressed = key, now

    def release(self):
        self.key = None

    def active_key(self, now):
        return self.key if now - self.pressed <= self.hold_timeout else None


class MotionEstimate:
    """Body-frame velocity from odometry pose differences over a short window.

    Poses are used instead of the twist field so the result does not depend on which frame the
    robot reports its twist in. Times are receive times, because the Go2 clock runs ahead of the PC.
    """

    def __init__(self, window=0.4, stale=0.5):
        self.window, self.stale = window, stale
        self.samples = deque()

    def add(self, now, x, y, yaw):
        self.samples.append((now, x, y, yaw))
        while now - self.samples[0][0] > self.window:
            self.samples.popleft()

    def pose(self, now):
        if not self.samples or now - self.samples[-1][0] > self.stale:
            return None
        return self.samples[-1][1:]

    def velocity(self, now):
        if self.pose(now) is None:
            return None
        (t0, x0, y0, yaw0), (t1, x1, y1, yaw1) = self.samples[0], self.samples[-1]
        dt = t1 - t0
        if dt < self.window / 2:
            return None
        dx, dy = (x1 - x0) / dt, (y1 - y0) / dt
        turned = math.remainder(yaw1 - yaw0, math.tau)
        yaw = yaw0 + turned / 2     # heading in the middle of the window
        return (math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy, turned / dt)


def hint_for(command, real, held):
    """A short label when the measured motion disagrees with a command held for `held` seconds."""
    if real is None:
        return "NO_ODOM"
    if held < SETTLE:
        return ""
    commanded, moving = math.hypot(command[0], command[1]), math.hypot(real[0], real[1])
    if not any(command):
        return "MOVING_WITHOUT_COMMAND" if moving > 0.05 or abs(real[2]) > 0.15 else ""
    if commanded:
        if moving < 0.3 * commanded:
            return "BLOCKED"
        sideways = abs(real[0] * command[1] - real[1] * command[0]) / commanded
        if sideways > max(0.05, 0.5 * commanded) or abs(real[2] - command[2]) > 0.2:
            return "DEFLECTED"
    elif abs(real[2]) < 0.3 * abs(command[2]):
        return "BLOCKED"
    return ""


def clearances(points, front_edge=0.4, half_width=0.35, body_half_width=0.30, min_points=3):
    """Free distance ahead and to each side, in metres from the body centre (base_link).

    `ahead` looks at a strip as wide as the robot plus a margin. `left`/`right` look beside the
    body. Points closer than body_half_width are skipped: a cluster next to the right flank shows
    up in every field recording (probably the LAN cable). The third-nearest point is used so one
    stray return does not set the distance. None means too few points, not "clear".
    """
    import numpy as np

    def nearest(values):
        return float(np.partition(values, min_points - 1)[min_points - 1]) if len(values) >= min_points else None

    x, y = points[:, 0], points[:, 1]
    beside = np.abs(x) <= front_edge   # only what is next to the body, not a wall ahead
    return {"ahead": nearest(x[(x > front_edge) & (np.abs(y) <= half_width)]),
            "left": nearest(y[beside & (y > body_half_width)]),
            "right": nearest(-y[beside & (y < -body_half_width)])}


def load_lidar_profile():
    """(rotation, translation, lidar frame, cloud topic, crop settings) from the team's field configs."""
    import yaml
    if str(PERCEPTION) not in sys.path:
        sys.path.insert(0, str(PERCEPTION))   # works without a built workspace
    from go2_perception.geometry import quaternion_matrix
    profile = yaml.safe_load((PERCEPTION / "config/go2_field.yaml").read_text(encoding="utf-8"))
    detector = yaml.safe_load((PERCEPTION / "config/perception.yaml").read_text(encoding="utf-8"))
    detector = detector["/**/object_detector"]["ros__parameters"]
    crop = {name: detector[name] for name in ("min_z", "max_z", "max_range", "self_box")}
    return (quaternion_matrix(*profile["quaternion_xyzw"]), profile["translation_m"],
            profile["lidar_frame"], profile["cloud_topic"], crop)


def fake_request():
    ns = SimpleNamespace
    return ns(header=ns(identity=ns(id=0, api_id=0), policy=ns(noreply=False)), parameter="")


def say(text):
    """Print a full line without leaving pieces of the status line behind."""
    sys.stdout.write("\r\x1b[2K" + text + "\n")
    sys.stdout.flush()


def number(value, width=5, digits=2, signed=True):
    if value is None:
        return "-".rjust(width)
    return f"{value:{'+' if signed else ''}{width}.{digits}f}"


def make_node(args, log):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry

    if args.dry_run:
        request_type, response_type = fake_request, None
    else:
        from unitree_api.msg import Request, Response
        request_type, response_type = Request, Response

    class AvoidTeleop(Node):
        def __init__(self):
            super().__init__("avoid_teleop_test")
            self.dry = args.dry_run
            self.speed, self.yaw_speed = args.speed, args.yaw_speed
            self.deadman = Deadman(args.hold_timeout)
            self.motion = MotionEstimate()
            self.avoid = self.original = None       # built-in avoidance: now / before this script
            self.in_control = self.asked_control = False
            self.command, self.command_since = (0.0, 0.0, 0.0), time.monotonic()
            self.clear, self.clear_time = {}, -math.inf
            self.waiting, self.replies, self.polls = set(), {}, set()
            self.events, self.marks, self.ticks = [], 0, 0
            self.start = time.monotonic()
            self.publisher = None if self.dry else self.create_publisher(request_type, REQUEST_TOPIC, 10)
            if not self.dry:
                self.create_subscription(response_type, RESPONSE_TOPIC, self.on_response, 10)
            self.create_subscription(Odometry, args.odom_topic, self.on_odom, qos_profile_sensor_data)
            self.lidar = None
            if not args.no_lidar:
                self.setup_lidar()
            self.timers_ = [self.create_timer(1.0 / SEND_RATE, self.tick), self.create_timer(2.0, self.poll)]

        # --- obstacles_avoid service -------------------------------------------------------

        def send(self, api_id, parameter, noreply=False):
            request = request_type()
            request.header.identity.id = time.monotonic_ns()
            request.header.identity.api_id = api_id
            request.header.policy.noreply = noreply
            request.parameter = json.dumps(parameter, allow_nan=False)
            if self.publisher is not None:
                self.publisher.publish(request)
            return request.header.identity.id

        def on_response(self, message):
            request_id, code = message.header.identity.id, message.header.status.code
            if message.header.identity.api_id == SWITCH_GET and code == 0 and (
                    request_id in self.polls or request_id in self.waiting):
                try:
                    enable = json.loads(message.data).get("enable")
                except (AttributeError, TypeError, ValueError):
                    enable = None
                if isinstance(enable, bool):
                    self.avoid = enable
            self.polls.discard(request_id)
            if request_id in self.waiting:
                self.waiting.discard(request_id)
                self.replies[request_id] = code

        def call(self, api_id, parameter, timeout=2.0):
            """Send and wait for the reply. Returns the status code, or None when nothing came back."""
            if self.dry:
                if api_id == SWITCH_SET:
                    self.avoid = parameter["enable"]
                elif api_id == SWITCH_GET and self.avoid is None:
                    self.avoid = True
                return 0
            request_id = self.send(api_id, parameter)
            self.waiting.add(request_id)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and request_id not in self.replies:
                rclpy.spin_once(self, timeout_sec=0.05)
            self.waiting.discard(request_id)
            return self.replies.pop(request_id, None)

        def read_avoid(self):
            self.avoid = None if not self.dry else self.avoid
            return self.avoid if self.call(SWITCH_GET, {}) == 0 else None

        def set_avoid(self, enable):
            for _ in range(3):
                self.call(SWITCH_SET, {"enable": enable})
                if self.read_avoid() is enable:
                    return True
            return False

        def take_control(self):
            self.asked_control = True
            code = self.call(USE_API, {"is_remote_commands_from_api": True})
            self.in_control = code == 0
            return code

        def poll(self):
            if self.in_control and not self.dry:
                self.polls = {self.send(SWITCH_GET, {})}

        def release(self):
            """Stop, hand velocity control back, and put the avoidance switch back as it was."""
            for timer in self.timers_:
                timer.cancel()
            handed_back = True
            if self.asked_control:   # also when the answer to the take-over request was lost
                for _ in range(3):
                    self.send(MOVE, {"x": 0.0, "y": 0.0, "yaw": 0.0, "mode": 0}, noreply=True)
                    rclpy.spin_once(self, timeout_sec=0.05)
                handed_back = self.call(USE_API, {"is_remote_commands_from_api": False}) == 0
            self.in_control = False
            restored = self.original is None or self.avoid is self.original or self.set_avoid(self.original)
            return handed_back, restored

        # --- sensing -----------------------------------------------------------------------

        def on_odom(self, message):
            p, q = message.pose.pose.position, message.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            if all(math.isfinite(v) for v in (p.x, p.y, yaw)):
                self.motion.add(time.monotonic(), p.x, p.y, yaw)

        def setup_lidar(self):
            try:
                from sensor_msgs.msg import PointCloud2
                rotation, translation, frame, topic, crop = load_lidar_profile()
                from go2_perception.geometry import crop_obstacles, transform_points
                from go2_perception.pointcloud import read_xyz
            except Exception as error:   # optional: the drive test works without distances
                say(f"LiDAR distances off ({type(error).__name__}: {error})")
                return
            self.lidar = SimpleNamespace(rotation=rotation, translation=translation, frame=frame, crop=crop,
                                         read=read_xyz, transform=transform_points, crop_points=crop_obstacles,
                                         last=-math.inf, warned=False)
            self.create_subscription(PointCloud2, args.cloud_topic or topic, self.on_cloud, qos_profile_sensor_data)

        def on_cloud(self, message):
            lidar, now = self.lidar, time.monotonic()
            if now - lidar.last < 0.2:
                return
            lidar.last = now
            if message.header.frame_id != lidar.frame:
                if not lidar.warned:
                    lidar.warned = True
                    say(f"LiDAR distances off: cloud frame is {message.header.frame_id!r}, expected {lidar.frame!r}")
                return
            points = lidar.transform(lidar.read(message), lidar.rotation, lidar.translation)
            points = lidar.crop_points(points, **lidar.crop)
            self.clear = clearances(points, front_edge=lidar.crop["self_box"][1])
            self.clear_time = now

        # --- driving -----------------------------------------------------------------------

        def note(self, event):
            self.events.append(event)

        def mark(self):
            self.marks += 1
            self.note(f"mark {self.marks}")
            say(f"--- marker {self.marks} at {time.monotonic() - self.start:.1f} s")

        def tick(self):
            now = time.monotonic()
            command = command_for(self.deadman.active_key(now), self.speed, self.yaw_speed)
            if not self.in_control:
                command = (0.0, 0.0, 0.0)
            if command != self.command:
                self.command, self.command_since = command, now
            if self.in_control:
                self.send(MOVE, {"x": command[0], "y": command[1], "yaw": command[2], "mode": 0}, noreply=True)
            real, pose = self.motion.velocity(now), self.motion.pose(now)
            clear = self.clear if now - self.clear_time <= 1.0 else {}
            hint = hint_for(command, real, now - self.command_since) if self.in_control else ""
            if log is not None:
                row = [f"{now - self.start:.3f}", "" if self.avoid is None else int(self.avoid),
                       *(f"{v:.3f}" for v in command),
                       *(("", "", "") if real is None else (f"{v:.3f}" for v in real)),
                       *(("", "", "") if pose is None else (f"{v:.3f}" for v in pose)),
                       *("" if clear.get(k) is None else f"{clear[k]:.2f}" for k in ("ahead", "left", "right")),
                       hint, "; ".join(self.events)]
                log.writerow(row)
            self.events.clear()
            self.ticks += 1
            if self.ticks % 2 == 0:
                self.show(command, real, clear, hint)

        def show(self, command, real, clear, hint):
            avoid = "?? " if self.avoid is None else "ON " if self.avoid else "OFF"
            real = real or (None, None, None)
            line = (f"avoid {avoid}| cmd fwd {number(command[0])} left {number(command[1])} turn {number(command[2])}"
                    f" | real fwd {number(real[0])} left {number(real[1])} turn {number(real[2])}")
            if self.lidar is not None:
                line += (f" | ahead {number(clear.get('ahead'), 4, 2, False)} L {number(clear.get('left'), 4, 2, False)}"
                         f" R {number(clear.get('right'), 4, 2, False)} m")
            if not self.in_control:
                line = "[NOT IN CONTROL: press Enter] " + line
            sys.stdout.write("\r\x1b[2K" + line + (f" | {hint}" if hint else ""))
            sys.stdout.flush()

        def on_key(self, key):
            now = time.monotonic()
            if key in KEYS:
                self.deadman.press(key, now)
            elif key == " ":
                self.deadman.release()
                self.note("stop key")
            elif key in "+=-_":
                step = 0.05 if key in "+=" else -0.05
                self.speed = round(min(SPEED_RANGE[1], max(SPEED_RANGE[0], self.speed + step)), 2)
                self.yaw_speed = round(min(YAW_RANGE[1], max(YAW_RANGE[0], self.yaw_speed + 2 * step)), 2)
                self.note(f"speed {self.speed}")
                say(f"speed {self.speed:.2f} m/s, turn {self.yaw_speed:.2f} rad/s")
            elif key == "m":
                self.mark()
            elif key == "o" and self.avoid is not None:
                self.deadman.release()
                target = not self.avoid
                done = self.set_avoid(target)
                self.note(f"avoid {'on' if target else 'off'} {'ok' if done else 'FAILED'}")
                say(f"avoidance -> {'ON' if target else 'OFF'}" if done else "avoidance switch did not change")

    return AvoidTeleop()


def read_keys(fd):
    keys = ""
    while select.select([fd], [], [], 0)[0]:
        data = os.read(fd, 64)
        if not data:
            raise EOFError
        keys += data.decode("utf-8", "ignore")
    return keys.lower()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--speed", type=float, default=0.2, help="forward/sideways speed in m/s (default 0.2)")
    parser.add_argument("--yaw-speed", type=float, default=0.4, help="turning speed in rad/s (default 0.4)")
    parser.add_argument("--avoid-off", action="store_true", help="start with the built-in avoidance off")
    parser.add_argument("--hold-timeout", type=float, default=0.7,
                        help="seconds without a key repeat before stopping (default 0.7; "
                             "must be longer than the keyboard's repeat delay)")
    parser.add_argument("--odom-topic", default="/utlidar/robot_odom")
    parser.add_argument("--cloud-topic", default="", help="default: cloud_topic of go2_field.yaml")
    parser.add_argument("--no-lidar", action="store_true", help="do not compute obstacle distances")
    parser.add_argument("--log-dir", default=str(Path(__file__).resolve().parent / "logs"))
    parser.add_argument("--no-log", action="store_true")
    parser.add_argument("--yes", action="store_true", help="do not ask before taking control")
    parser.add_argument("--dry-run", action="store_true", help="send nothing; works without the robot")
    args = parser.parse_args(argv)
    if not SPEED_RANGE[0] <= args.speed <= SPEED_RANGE[1]:
        parser.error(f"--speed must be between {SPEED_RANGE[0]} and {SPEED_RANGE[1]} m/s")
    if not YAW_RANGE[0] <= args.yaw_speed <= YAW_RANGE[1]:
        parser.error(f"--yaw-speed must be between {YAW_RANGE[0]} and {YAW_RANGE[1]} rad/s")
    if not 0.2 <= args.hold_timeout <= 2.0:
        parser.error("--hold-timeout must be between 0.2 and 2.0 s")
    return args


def prepare(node, args):
    """Check the robot answers, set the avoidance switch, and take velocity control. None when ready."""
    import rclpy
    until = time.monotonic() + 1.0
    while time.monotonic() < until:     # let discovery see what else is running
        rclpy.spin_once(node, timeout_sec=0.05)
    if node.dry:
        node.original = node.read_avoid()
    else:
        if node.count_publishers("/go2_nav/bridge_status"):
            return "The navigation bridge is running. Stop run_guide.sh / mat_navigate.py first."
        until = time.monotonic() + 5.0
        while node.publisher.get_subscription_count() == 0 and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.publisher.get_subscription_count() == 0:
            if not os.environ.get("GO2_NETWORK_INTERFACE"):
                hint = ("This machine has no network interface with a 192.168.123.x address, so ROS cannot see "
                        "the robot even if ping works.")
                if "microsoft" in os.uname().release.lower():
                    hint += (" On WSL this needs mirrored networking: double-click "
                             "scripts/windows/step2_connect_go2_from_windows.bat in Windows.")
                return f"Nothing is listening on {REQUEST_TOPIC}. {hint}"
            return (f"Nothing is listening on {REQUEST_TOPIC} through {os.environ['GO2_NETWORK_INTERFACE']}. "
                    "Check the cable and that the robot is on.")
        node.original = node.read_avoid()
        if node.original is None:
            return f"No answer on {RESPONSE_TOPIC}: this robot or firmware may not offer the obstacles_avoid API."
    wanted = not args.avoid_off
    say(f"Built-in avoidance was {'ON' if node.original else 'OFF'}; this run starts with it {'ON' if wanted else 'OFF'}.")
    if not args.yes:
        say("Robot standing, space around it, remote controller in someone's hand? Enter to take control, Ctrl+C to quit.")
        hinted = False
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            keys = read_keys(sys.stdin.fileno())
            if "\n" in keys or "\r" in keys:
                break
            if not hinted and any(key in KEYS for key in keys):
                hinted = True
                say("Movement keys do nothing yet: press Enter first to take control.")
    if node.avoid is not wanted and not node.set_avoid(wanted):
        return "The avoidance switch did not change."
    code = node.take_control()
    if code != 0:
        return f"The robot refused API velocity control (UseRemoteCommandFromApi: {'no answer' if code is None else code})."
    return None


def main(argv=None):
    args = parse_args(argv)
    if not sys.stdin.isatty():
        print("Run this in an interactive terminal: it reads single key presses.", file=sys.stderr)
        return 2
    try:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        if not args.dry_run:
            import unitree_api.msg  # noqa: F401
    except ImportError as error:
        print(f"{error}\nRun `source scripts/env_go2.sh` first (ROS 2 Humble and unitree_ros2), "
              "or use --dry-run to try the keys without the robot.", file=sys.stderr)
        return 2
    if not args.dry_run and os.environ.get("RMW_IMPLEMENTATION") != "rmw_cyclonedds_cpp":
        print("Warning: RMW_IMPLEMENTATION is not rmw_cyclonedds_cpp; the Go2 will probably not be visible.",
              file=sys.stderr)

    log_file = log = None
    if not args.no_log:
        folder = Path(args.log_dir)
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f"avoid_teleop_{datetime.now():%Y%m%d_%H%M%S}{'_dryrun' if args.dry_run else ''}.csv"
        log_file = path.open("w", newline="", encoding="utf-8")
        log = csv.writer(log_file)
        log.writerow(LOG_FIELDS)

    def interrupt(signum, frame):
        raise KeyboardInterrupt
    # rclpy's own SIGINT handling shuts the context down before the stop and hand-back can be sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for name in ("SIGINT", "SIGTERM", "SIGHUP"):
        signal.signal(getattr(signal, name), interrupt)
    fd = sys.stdin.fileno()
    terminal = termios.tcgetattr(fd)
    node, result = None, 0
    try:
        tty.setcbreak(fd)   # single keys without Enter; Ctrl+C still raises SIGINT
        node = make_node(args, log)
        if args.dry_run:
            say("DRY RUN: nothing is sent to the robot.")
        problem = prepare(node, args)
        if problem:
            say("Stopped: " + problem)
            result = 1
        else:
            say(f"In control. w/s a/d q/e move, space stops, o avoidance, m marker, +/- speed, Ctrl+C quits. "
                f"Speed {node.speed:.2f} m/s.")
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.02)
                for key in read_keys(fd):
                    node.on_key(key)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        for name in ("SIGINT", "SIGTERM", "SIGHUP"):
            signal.signal(getattr(signal, name), signal.SIG_IGN)   # finish the hand-back uninterrupted
        sys.stdout.write("\n")
        if node is not None:
            try:
                handed_back, restored = node.release()
                if not handed_back:
                    print("WARNING: no confirmation that velocity control went back to the remote controller.")
                if not restored:
                    print("WARNING: the avoidance switch could not be put back to "
                          f"{'ON' if node.original else 'OFF'}. See navigation/MANUAL.md for the manual command.")
                elif not node.asked_control:
                    print("Quit before taking control; nothing was changed on the robot.")
                else:
                    print(f"Stopped. Control handed back; built-in avoidance is {'ON' if node.original else 'OFF'} as before.")
            finally:
                node.destroy_node()
        rclpy.try_shutdown()
        termios.tcsetattr(fd, termios.TCSADRAIN, terminal)
        if log_file is not None:
            log_file.close()
            print(f"Log: {log_file.name}")
    return result


if __name__ == "__main__":
    sys.exit(main())
