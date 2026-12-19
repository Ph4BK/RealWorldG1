"""Opt-in normal-to-walk-line P feedback. Pure code; no ROS or publishing.

Parameters are the 12-11 strong-trial candidates, not a calibrated guarantee.
The caller supplies the existing navigation pose and aligned segment in map.
"""
import math


class WalkLateral:
    def __init__(self):
        self.key = None
        self.source = self.time = None
        self.filtered = self.normal = 0.
        self.status = dict(active=False)

    def apply(self, now, pose, source, origin, axis, velocity, policy, cap=.5, normal_floor=0.):
        if (not isinstance(source, int) or isinstance(source, bool) or source <= 0 or
                not all(math.isfinite(v) for v in (now, *pose, *origin, *axis, *velocity, cap,normal_floor)) or
                cap <= 0 or not 0 <= normal_floor <= .20):
            raise ValueError('invalid lateral feedback input')
        length = math.hypot(*axis)
        if length < 1e-9:
            raise ValueError('missing walk axis')
        ux, uy = (v/length for v in axis)
        dx, dy = pose[0]-origin[0], pose[1]-origin[1]
        raw = -dx*uy+dy*ux
        key = (tuple(origin), (ux, uy))
        if key != self.key:
            self.key, self.source, self.time = key, source, now
            self.filtered = self.normal = 0.
        if source < self.source or now < self.time:
            raise ValueError('lateral feedback clock regression')
        dt = now-self.time
        if dt > .1+1e-9:
            # A pause/turn never releases a stored correction as a sudden step.
            self.normal = 0.
            dt = 0.
        if source != self.source:
            alpha = -math.expm1(-(source-self.source)/1e9/policy.walk_lateral_filter_s)
            self.filtered += alpha*(raw-self.filtered)
            self.source = source
        target = -math.copysign(min(policy.walk_lateral_max_vy,
            policy.walk_lateral_gain*max(0., abs(self.filtered)-policy.walk_lateral_deadband_m)), self.filtered)
        if target and normal_floor:
            target=math.copysign(max(abs(target),normal_floor),target)
        delta = policy.walk_lateral_slew*dt
        self.normal += max(-delta, min(delta, target-self.normal))
        self.time = now
        angle = math.atan2(uy, ux)-pose[2]
        # Add only line-normal translation. The navigation yaw command is kept.
        vx = velocity[0]-self.normal*math.sin(angle)
        vy = velocity[1]+self.normal*math.cos(angle)
        scale = min(1., cap/max(math.hypot(vx, vy), 1e-12))
        command = (vx*scale, vy*scale, velocity[2])
        self.status = dict(active=True, raw_m=raw, filtered_m=self.filtered,
            target_normal_mps=target, normal_mps=self.normal, vx=command[0],
            vy=command[1], wz=command[2], origin=list(origin), axis=[ux, uy], source_stamp_ns=source,
            normal_floor_mps=normal_floor)
        return command


def trajectory(pose, velocity, horizon):
    """Constant body twist; <=1cm/20ms chords for the existing inflated grid.

    This extends the centre-path check to lateral/turn motion; it is not a new
    three-dimensional body/arm swept-volume or measured braking certificate.
    """
    vx, vy, wz = velocity
    steps = max(1, math.ceil(horizon/.02), math.ceil(math.hypot(vx, vy)*horizon/.01))
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    previous = (x, y)
    for i in range(1, steps+1):
        t = horizon*i/steps
        if abs(wz) < 1e-9:
            dx, dy = vx*t, vy*t
        else:
            a, b = math.sin(wz*t)/wz, (1.-math.cos(wz*t))/wz
            dx, dy = vx*a-vy*b, vx*b+vy*a
        current = (x+c*dx-s*dy, y+s*dx+c*dy)
        yield previous, current
        previous = current
