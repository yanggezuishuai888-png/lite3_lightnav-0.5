"""Planar body/odom conversion and an intentionally slow trial controller."""
from typing import NamedTuple
from math import atan2, cos, hypot, isfinite, pi, radians, sin, sqrt


def wrap(yaw):
    return (yaw + pi) % (2 * pi) - pi


def to_odom(origin, points):
    x0, y0, yaw0 = origin
    c, s = cos(yaw0), sin(yaw0)
    return tuple((x0 + c*x - s*y, y0 + s*x + c*y, wrap(yaw0 + yaw))
                 for x, y, yaw in points)


MIN_LOOKAHEAD = 0.25
MAX_LOOKAHEAD = 0.55
LOOKAHEAD_SECONDS = 1.5
PREVIEW_DISTANCE = 0.90
# Only extend pursuit on a gentle bend beyond a nearly straight approach.
BEND_MIN_LOOKAHEAD = 1.10
BEND_MAX_LOOKAHEAD = 1.40
BEND_PREVIEW_DISTANCE = 1.50
BEND_ENTRY_SPEED = 0.15
BEND_FULL_SPEED = 0.30
BEND_MAX_ARC_ERROR = 0.05
MID_LOOKAHEAD_SECONDS = 2.7
MID_MAX_LOOKAHEAD = 0.80
MID_PREVIEW_DISTANCE = 1.20
BEND_MIN_OFFSET = 0.06
BEND_MIN_YAW = radians(7)
BEND_MAX_YAW = radians(30)
TURN_ENTER = radians(45)
TURN_EXIT = radians(15)
FORWARD_MARGIN = 0.045
ZERO = (0.0, 0.0)


class TrackingDecision(NamedTuple):
    velocity: tuple
    kind: str
    valid_count: int
    target_index: int | None
    target_xy: tuple | None = None
    lookahead_m: float | None = None
    curvature: float | None = None
    preview_angle: float | None = None
    heading_error: float | None = None
    speed_limit: float | None = None
    extended_lookahead: bool = False


NONE = TrackingDecision(ZERO, "none", 0, None)


def trial_velocity(points, current, max_linear, max_angular):
    return tracking_decision(points, current, max_linear, max_angular).velocity


def _circle_target(path, radius):
    """First outward intersection on the remaining polyline, or its short endpoint."""
    for i, (x, y, yaw, index) in enumerate(path):
        if hypot(x, y) < radius:
            continue
        if i == 0:
            return path[0]
        a, b, prev_yaw, _ = path[i - 1]
        dx, dy = x-a, y-b
        norm = dx*dx + dy*dy
        if norm < 1e-12:
            return path[i]
        dot = a*dx + b*dy
        t = (sqrt(max(0., dot*dot + norm*(radius*radius-a*a-b*b))) - dot) / norm
        t = min(1., max(0., t))
        return a+t*dx, b+t*dy, wrap(prev_yaw+t*wrap(yaw-prev_yaw)), index
    return path[-1]


def _remaining_path(local):
    """Advance from the nearest projection on the first continuous forward run."""
    first = next((i for i, p in enumerate(local) if p[0] > FORWARD_MARGIN), None)
    if first is None:
        return [], 0
    end = first + 1
    while end < len(local) and local[end][0] > FORWARD_MARGIN:
        end += 1
    # Include the start of the segment straddling the forward cutoff for interpolation.
    path = local[max(0, first-1):end]
    best = hypot(*path[0][:2])
    start = 0
    foot = path[0]
    for i, (p, q) in enumerate(zip(path, path[1:])):
        dx, dy = q[0]-p[0], q[1]-p[1]
        norm = dx*dx+dy*dy
        if norm < 1e-12:
            continue
        t = min(1., max(0., -(p[0]*dx+p[1]*dy)/norm))
        x, y = p[0]+t*dx, p[1]+t*dy
        distance = hypot(x,y)
        if distance > best + 1e-6:
            break  # never jump across a bend to a later close pass
        best, start = distance, i+1
        foot = (x,y,wrap(p[2]+t*wrap(q[2]-p[2])),q[3])
        if t < 1.:
            break
    if not start or foot[:2] == path[start][:2]:
        return path[start:], end-first
    return [foot] + path[start:], end-first


def _spin_target(local, max_angular):
    """A rotation can fill the horizon or precede a walk in a new direction."""
    sweep = local[0][2]
    headings = []
    for x, y, yaw, i in local:
        if hypot(x, y) > 0.15:
            break
        sweep += wrap(yaw - sweep)
        headings.append((sweep, i))
    if not headings or abs(sweep) <= 0.12:
        return None
    if len(headings) < len(local):
        # Mixed rotate-then-walk: require consistent rotation near the current
        # position, plus a first outgoing segment in the predicted direction.
        if len(headings) < 3 or abs(sweep) < TURN_ENTER:
            return None
        steps = [b[0]-a[0] for a,b in zip(headings, headings[1:])]
        if any(delta*sweep <= 0 for delta in steps) or abs(sweep-headings[0][0]) < 0.3:
            return None
        x, y, _, _ = local[len(headings)]
        if abs(wrap(atan2(y, x)-sweep)) > radians(35):
            return None
    # Use a remaining heading on the intended side even across the ±pi cut.
    turns = [(a, i) for a, i in headings if abs(a) >= 0.25 and a*sweep > 0]
    heading, index = turns[0] if turns else headings[-1]
    w = max(-max_angular, min(max_angular, 1.6 * heading))
    return TrackingDecision((0., w), "turn", len(turns) or 1, index,
                            heading_error=heading)


def _gentle_bend(path, near):
    """Check the remaining continuous path in the current body frame."""
    if abs(near.heading_error) > radians(5) or near.preview_angle > radians(10):
        return False
    x, y, yaw, _ = path[-1]
    if (x < BEND_MIN_LOOKAHEAD or abs(y) < BEND_MIN_OFFSET or y*yaw <= 0.
            or not BEND_MIN_YAW <= abs(yaw) <= BEND_MAX_YAW):
        return False
    # Reject folds, sharp corners and changes of direction within the horizon.
    side = 1. if y > 0. else -1.
    for a, b in zip(path, path[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        if (dx < 0. or abs(dy) > 0.7*dx or side*dy < -0.02
                or not -radians(5) <= side*b[2] <= BEND_MAX_YAW):
            return False
    return True


def _arc_follows_path(path, target):
    """Bound corner cutting at intermediate waypoints, not obstacle clearance."""
    k = target.curvature
    for x, y, _, _ in path:
        if x > target.target_xy[0]:
            break
        if x < 0.:
            continue
        # Radial error to the pursuit circle, rationalized for k near zero.
        error = abs(k*(x*x+y*y) - 2*y) / (1 + hypot(k*x, 1-k*y))
        if error > BEND_MAX_ARC_ERROR:
            return False
    return True


def tracking_decision(points, current, max_linear, max_angular, *,
                      speed=None, rotating=False, origin=None):
    """Stateless geometric target. Rotation confirmation and ramps run in the control loop."""
    if not points:
        return NONE
    x0, y0, yaw0 = current
    c, s = cos(yaw0), sin(yaw0)

    def local_point(point, index):
        x, y, yaw = point
        dx, dy = x-x0, y-y0
        return c*dx+s*dy, -s*dx+c*dy, wrap(yaw-yaw0), index

    local = [local_point(p,i) for i,p in enumerate(points)]
    if not all(isfinite(v) for p in local for v in p[:3]):
        return NONE
    spin = _spin_target(local, max_angular)
    if spin is not None:
        return spin

    if origin is not None:
        # Capture pose is only an interpolation anchor, never a forward candidate.
        anchor = local_point(origin, -1)
        if anchor[0] <= FORWARD_MARGIN:
            local.insert(0, anchor)
    path, count = _remaining_path(local)
    if not path:
        # A purely lateral path has no forward candidate. Only align the body if
        # the nearby displacement AND predicted orientation agree. Never strafe.
        side = [p for p in local if p[3] >= 0 and hypot(*p[:2]) >= 0.15]
        if side:
            x, y, heading, index = side[0]
            angle = atan2(y, x)
            if (abs(x) <= FORWARD_MARGIN and abs(y) <= MAX_LOOKAHEAD
                    and abs(wrap(heading-angle)) < radians(30)):
                w = max(-max_angular, min(max_angular, 1.6 * angle))
                return TrackingDecision((0., w), "turn", 1, index, (x, y), heading_error=angle)
        return NONE
    speed = max_linear if speed is None else speed
    lookahead = min(MAX_LOOKAHEAD, max(MIN_LOOKAHEAD, LOOKAHEAD_SECONDS * speed))
    near = _pursuit(path, count, lookahead, PREVIEW_DISTANCE, max_linear, max_angular,
                    TURN_EXIT if rotating else TURN_ENTER)
    if (rotating or near.kind != "forward" or speed < BEND_ENTRY_SPEED
            or not _gentle_bend(path, near)):
        return near
    # A delayed prediction has less path remaining in the current body frame.
    # Never extrapolate a target past its last point.
    weight = min(1., (speed-BEND_ENTRY_SPEED)/(BEND_FULL_SPEED-BEND_ENTRY_SPEED))
    extended = min(hypot(*path[-1][:2]), BEND_MIN_LOOKAHEAD +
                   weight*(BEND_MAX_LOOKAHEAD-BEND_MIN_LOOKAHEAD))
    far = _pursuit(path, count, extended, BEND_PREVIEW_DISTANCE, max_linear, max_angular,
                   TURN_ENTER)
    if (far.kind != "forward" or far.target_xy[1]*path[-1][1] <= 0.
            or abs(far.heading_error) > radians(10) or not _arc_follows_path(path, far)):
        return near
    # Retain the old mid-path speed check even when steering near the endpoint.
    mid_distance = min(MID_MAX_LOOKAHEAD, MID_LOOKAHEAD_SECONDS*speed)
    mid = _pursuit(path, count, mid_distance, MID_PREVIEW_DISTANCE,
                   max_linear, max_angular, TURN_ENTER)
    if mid.kind != "forward":
        return near
    v = min(near.velocity[0], mid.velocity[0], far.velocity[0])
    return far._replace(velocity=(v, v*far.curvature), extended_lookahead=True,
                        speed_limit=min(near.speed_limit, mid.speed_limit, far.speed_limit))


def _pursuit(path, count, lookahead, preview, max_linear, max_angular, turn_threshold):
    x, y, heading, index = _circle_target(path, lookahead)
    if x <= FORWARD_MARGIN:
        return NONE
    bearing = atan2(y, x)
    if abs(bearing) >= turn_threshold:
        w = max(-max_angular, min(max_angular, 1.6 * bearing))
        return TrackingDecision((0., w), "turn", count, index, (x,y), lookahead,
                                heading_error=bearing)

    k = 2*y/(x*x+y*y)
    # Steering uses only the chosen pursuit point. Preview regulates speed.
    fx, fy, far_yaw, _ = _circle_target(path, preview)
    bend = 0.
    if hypot(fx-x, fy-y) > 0.08:
        chord_change = wrap(atan2(fy-y, fx-x) - bearing)
        bend = max(abs(chord_change), abs(wrap(far_yaw-heading)))
    severity = min(1., max(0., (bend-radians(5))/radians(40)))
    preview_limit = max_linear * (1.-0.55*severity)
    curve_limit = max_angular / max(abs(k), 1e-9)
    # A short remaining path should slow the robot. A short lookahead alone should not.
    limit = min(max_linear, curve_limit, 0.7*hypot(*path[-1][:2]))
    v = min(limit, preview_limit)
    w = max(-max_angular, min(max_angular, v*k))
    return TrackingDecision((v, w), "forward", count, index, (x,y), lookahead,
                            k, bend, bearing, limit)


class TurnGate:
    """Two new image stamps in the same direction, with the base stopped, before rotation."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.direction = 0
        self.stamp = None
        self.confirmations = 0
        self.rotating = False

    def update(self, decision, stamp, stopped):
        if decision.kind != "turn":
            self.reset()
            return False
        direction = 1 if decision.velocity[1] > 0 else -1
        if self.direction != direction:
            self.reset()
            self.direction = direction
        if self.stamp != stamp:
            self.stamp = stamp
            self.confirmations = min(2, self.confirmations+1)
        self.rotating = self.confirmations >= 2 and stopped
        return self.rotating


def ramp_velocity(previous, decision, dt):
    """Slew regular commands. Geometry limits and explicit stops take priority."""
    v, w = decision.velocity
    if decision.kind == "none":
        return ZERO
    pv, pw = previous
    dt = min(0.05, max(0., dt))
    v = max(pv-0.8*dt, min(pv+0.5*dt, v))
    if decision.kind == "turn":
        v = 0.
    else:
        v = min(v, decision.speed_limit)
        w = max(-abs(w), min(abs(w), v*decision.curvature))
    w = max(pw-1.2*dt, min(pw+1.2*dt, w))
    return v, w


def braking_velocity(points, current, target, previous, time_scale):
    """Reduce a tracked command without starting a new manoeuvre on old data."""
    x, y, yaw = current
    # Longitudinal clearance to the predicted end, not arc length around a bend.
    end_x, end_y, _ = points[-1]
    ahead = (end_x - x) * cos(yaw) + (end_y - y) * sin(yaw)
    distance_scale = min(1.0, max(0.0, (ahead - 0.10) / 0.30))
    v, w = target
    last_v, last_w = previous
    if v <= 0 or last_v <= 0:
        return 0.0, 0.0
    scale = min(time_scale, distance_scale, last_v / v)
    # Never accelerate or reverse a turn during braking.
    angular = max(-abs(last_w), min(abs(last_w), w * scale)) if w * last_w > 0 else 0.0
    return v * scale, angular
