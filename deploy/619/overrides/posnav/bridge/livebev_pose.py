"""PC2 extension for the authenticated 619 bridge. No navigation/action client."""
import json
import math
import os
import threading
import time


FRAME = "d3_619_slam_world_x_forward_y_left_z_up_m"
FRESH_SECONDS = 2.0


def triple(values):
    if not isinstance(values, (tuple, list)) or len(values) != 3 or not all(
            type(v) in (float, int) and math.isfinite(v) for v in values):
        raise ValueError("Expected finite X, Y, yaw in radians")
    if abs(values[2]) > math.pi:
        raise ValueError("Yaw must be in radians within [-pi, pi]")
    return tuple(values)


def transform(pose, map_from_scene, inverse=False):
    x, y, yaw = triple(pose)
    tx, ty, a = map_from_scene
    if inverse:
        x, y, a = x - tx, y - ty, -a
        tx = ty = 0.
    c, s = math.cos(a), math.sin(a)
    return (c*x - s*y + tx, s*x + c*y + ty, math.atan2(math.sin(yaw+a), math.cos(yaw+a)))


class Localization:
    """All public callbacks share one lock across ROS and TCP threads."""
    def __init__(self, map_from_scene, publish_arrow, start, clock=time.monotonic):
        self.transform = triple(map_from_scene)
        self.publish_arrow, self.start, self.clock = publish_arrow, start, clock
        self.lock = threading.RLock()
        self.state, self.pose = {}, None
        self.status_at = self.pose_until = -math.inf
        self.pending = self.expected = None
        self.note = ""
        self.deadline = 0.

    def snapshot(self):
        with self.lock:
            now = self.clock()
            if self.pending and now > self.deadline:
                self.note = "Initialization timed out; inspect LiveBEV status"
                self.pending = None
            state, pose = "unavailable", None
            if now - self.status_at <= FRESH_SECONDS:
                if self.pending:
                    state = "initializing"
                elif self.state.get("running") is False:
                    state = "idle"
                elif self.state.get("running") is True:
                    state = "localizing"
                    fitness = self.state.get("fitness")
                    if (self.pose is not None and now < self.pose_until
                            and type(fitness) in (float, int) and .99 <= fitness <= 1.):
                        state, pose = "ready", self.pose
            return {"state": state, "frame": FRAME, "pose": pose,
                    "valid_for_s": max(0., min(self.pose_until-now, self.status_at+FRESH_SECONDS-now))
                                   if pose is not None else 0.,
                    "message": self.note or str(self.state.get("message", ""))}

    def on_pose(self, pose, frame, age):
        with self.lock:
            self.pose, self.pose_until = None, -math.inf
            if frame == "map" and 0 <= age < FRESH_SECONDS:
                self.pose = transform(pose, self.transform, inverse=True)
                self.pose_until = self.clock() + FRESH_SECONDS - age

    def initialize(self, values, frame):
        with self.lock:
            if frame != FRAME or self.snapshot()["state"] != "idle":
                raise ValueError("LiveBEV must report idle in the 619 frame")
            expected = transform(values, self.transform)
            self.note = ""
            self.arrow_stamp = self.publish_arrow(expected)
            self.expected, self.pending = expected, "arrow"
            self.deadline = self.clock() + 8

    def on_status(self, status):
        with self.lock:
            self.snapshot()  # expire a pending operation before accepting a late echo
            self.state, self.status_at = status, self.clock()
            if self.pending == "wait_running" and status.get("running") is True:
                self.pending = None
            if status.get("running") is not True:
                self.pose, self.pose_until = None, -math.inf

    def arrow_accepted(self, stamp, frame, values):
        with self.lock:
            self.snapshot()
            if self.pending != "arrow":
                return
            if self.state.get("running") is not False or self.clock()-self.status_at > FRESH_SECONDS:
                self.pending = None
                return
            if stamp != self.arrow_stamp or frame != "map":
                return
            try:
                actual = triple(values)
            except ValueError:
                return
            x, y, yaw = self.expected
            delta = actual[2] - yaw
            if (math.hypot(x-actual[0], y-actual[1]) > 1e-4 or
                    abs(math.atan2(math.sin(delta), math.cos(delta))) > 1e-4):
                return
            self.pending = "start"
            try:
                future = self.start()
                self.future = future
                future.add_done_callback(self.started)
            except Exception as exc:
                self.pending, self.note = None, str(exc)

    def started(self, future):
        with self.lock:
            if self.pending != "start" or self.future is not future:
                return
            try:
                result = future.result()
                self.note = "" if result.success else result.message
                if result.success and self.state.get("running") is not True:
                    self.pending = "wait_running"
                    return
            except Exception as exc:
                self.note = str(exc)
            self.pending = None


def attach(node, scene_frame):
    import yaml
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    with open(os.environ["G1_BRIDGE_CONFIG"], encoding="utf-8") as stream:
        action = yaml.safe_load(stream)["action"]
    if scene_frame != FRAME or action["coordinate_frame"] != FRAME:
        raise ValueError("LiveBEV localization requires the 619 action frame")
    arrow = node.create_publisher(PoseWithCovarianceStamped, "/g1/live_bev/initialpose_2d", 10)
    service = node.create_client(Trigger, "/g1/live_bev/start")

    def publish(values):
        if not arrow.get_subscription_count() or not service.service_is_ready():
            raise ValueError("LiveBEV arrow subscriber or start service unavailable")
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = node.get_clock().now().to_msg()
        x, y, yaw = values
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z = math.sin(yaw/2)
        msg.pose.pose.orientation.w = math.cos(yaw/2)
        arrow.publish(msg)
        return (msg.header.stamp.sec, msg.header.stamp.nanosec)

    loc = Localization(action.get("map_from_scene_xy_yaw", [0., 0., 0.]),
                       publish, lambda: service.call_async(Trigger.Request()))

    def receive(msg):
        p, q = msg.pose.position, msg.pose.orientation
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        stamp = msg.header.stamp
        age = (node.get_clock().now().nanoseconds - (stamp.sec*10**9 + stamp.nanosec))*1e-9
        try:
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
            loc.on_pose((p.x, p.y, yaw), msg.header.frame_id if abs(norm-1) < .01 else "", age)
        except ValueError:
            loc.on_pose(None, "", age)

    def status(msg):
        try:
            data = json.loads(msg.data)
            loc.on_status(data if isinstance(data, dict) else {})
        except ValueError:
            loc.on_status({})

    def accepted(msg):
        p, q, stamp = msg.pose.position, msg.pose.orientation, msg.header.stamp
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        loc.arrow_accepted((stamp.sec, stamp.nanosec), msg.header.frame_id, (p.x, p.y, yaw))

    node.create_subscription(PoseStamped, "/g1/live_bev/initial_arrow", accepted, 5)
    node.create_subscription(PoseStamped, "/g1/live_bev/robot", receive, 5)
    # LiveBEV republishes status every 0.5 s. Do not use a latched startup sample.
    node.create_subscription(String, "/g1/live_bev/status", status, 5)
    return loc
