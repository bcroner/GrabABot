"""Decides what base motion reaches the robot. No ROS here, so it can be tested anywhere.

Every number that arrives late, missing or malformed counts as a fault. The safety rules
themselves are the C++ CabinSupervisor, loaded from libcabin.so (build with `make lib`).
"""
import ctypes as C, json, math, os
from dataclasses import dataclass, field

HERE = os.path.dirname(os.path.abspath(__file__))
PHASES = ["Parked", "Taxi", "Takeoff", "Climb", "Cruise", "Descent", "Landing", "Evacuation"]
STATES = ["Stowed", "Working", "Stowing", "SafeStop", "Isolated"]
BASE_RADIUS = 0.25                       # m, centre to the farthest corner of the 33 x 34 cm base
STRETCH_MAX = 0.30                       # m/s, Stretch 3 datasheet base limit
MAX_AGE = {"scan": 0.5, "battery_temp": 5.0, "robot_battery": 5.0, "runstop": 0.5, "contact": 0.5}   # seconds
# Arm joints a planner may command, with the fastest each may go (m/s for lift and arm, rad/s for the rest). Placeholders.
# The driver also accepts wheel joints here (translate_mobile_base and others). They are left out on purpose: they would bypass the speed limit.
ARM_SPEED = {"joint_lift": 0.10, "wrist_extension": 0.10, "joint_arm": 0.10, "joint_wrist_yaw": 0.8, "joint_wrist_pitch": 0.8, "joint_wrist_roll": 0.8,
             "joint_gripper_finger_left": 0.5, "gripper_aperture": 0.5, "joint_head_pan": 0.8, "joint_head_tilt": 0.8}
LOW_VOLTS, NAN = 11.5, float("nan")      # volts: go home. Check against the robot's own battery guide.

class _In(C.Structure):
    _fields_ = [(n, C.c_double) for n in "now_s link_time_s vertical_g battery_c person_distance_m contact_force_n speed force".split()] + \
               [(n, C.c_int) for n in "phase seatbelt crew_stop crew_reset in_dock dock_locked sensors_ok hot".split()]
class _Out(C.Structure):
    _fields_ = [("max_speed", C.c_double), ("max_force", C.c_double)] + [(n, C.c_int) for n in "state return_to_dock lock_dock motors alert".split()] + [("reason", C.c_char * 96)]

def _lib():
    for name in ("libcabin.so", "libcabin.dylib"):
        p = os.path.join(HERE, "..", name)
        if os.path.exists(p):
            L = C.CDLL(p); L.gb_new.restype = C.c_void_p; L.gb_new.argtypes = [C.c_double] * 2; L.gb_free.argtypes = [C.c_void_p]
            L.gb_step.argtypes = [C.c_void_p, C.POINTER(_In), C.POINTER(_Out)]
            if L.gb_sizes(0) != C.sizeof(_In) or L.gb_sizes(1) != C.sizeof(_Out): raise RuntimeError("libcabin does not match gate.py: run `make lib`")
            return L
    raise RuntimeError("libcabin not found: run `make lib`")

def nearest(ranges, range_min, range_max):
    """Closest valid lidar return. In an aisle this is often a seat, which is the cautious answer. No returns at all is a fault."""
    r = [x for x in ranges if math.isfinite(x) and range_min <= x <= range_max]
    return min(r) if r else NAN

def check_arm_goal(names, points):
    """points: list of (positions, velocities). Returns (reason refused or "", velocities to use for every point).
    The driver uses its own, faster default when a goal has no velocity, so one is always filled in."""
    names = list(names); bad = [n for n in names if n not in ARM_SPEED]
    if bad: return f"not an arm joint: {', '.join(map(str, bad))}", []
    if not names or len(set(names)) != len(names): return "joint names missing or repeated", []
    if not points: return "no points", []
    out = []
    for pos, vel in points:
        pos, vel = list(pos), list(vel)
        if len(pos) != len(names) or len(vel) not in (0, len(names)) or not all(math.isfinite(x) for x in pos + vel): return "wrong number of values, or one that is not finite", []
        out.append([min(abs(v), ARM_SPEED[n]) if v else ARM_SPEED[n] for n, v in zip(names, vel or [0.0] * len(names))])
    return "", out

@dataclass
class Decision:
    linear: float = 0.0; angular: float = 0.0; state: str = "SafeStop"; reason: str = "starting"
    alert: bool = True; return_to_dock: bool = False; lock_dock: bool = False; arm_allowed: bool = False; faults: list = field(default_factory=list)

class Gate:
    def __init__(self, contact_sensor=True):
        self.L = _lib(); self.sup = self.L.gb_new(STRETCH_MAX, 0.25); self.need = [k for k in MAX_AGE if contact_sensor or k != "contact"]
        self.v, self.t, self.cab, self.link, self.cmd = {}, {}, None, -math.inf, {}; self.stop = self.reset = False
    def __del__(self):
        if getattr(self, "sup", None): self.L.gb_free(self.sup); self.sup = None

    def sample(self, name, value, now): self.v[name], self.t[name] = value, now
    def propose(self, source, linear, angular, now, hot=False):
        """source is 'task' or 'dock'. Only 'dock' is obeyed while stowing."""
        self.cmd[source] = (linear, angular, now, hot)
    def cabin(self, text, now):
        """Aircraft status as JSON. A bad message is ignored, so the link then times out."""
        try:
            d = json.loads(text); g = float(d["vertical_g"])
            if d["phase"] not in PHASES or not math.isfinite(g) or any(type(d[k]) is not bool for k in ("seatbelt", "in_dock", "dock_locked")): return False
        except (ValueError, KeyError, TypeError): return False
        self.cab, self.link = d, now; return True

    def step(self, now):
        faults = [k for k in self.need if k not in self.t or not 0 <= now - self.t[k] <= MAX_AGE[k]]
        c = self.cab or {"phase": "Taxi", "vertical_g": 1.0, "seatbelt": True, "in_dock": False, "dock_locked": False}
        if self.cab is None: faults.append("cabin status")
        num = lambda k: float(self.v.get(k, NAN))
        for k in ("scan", "battery_temp", "robot_battery"):
            if k not in faults and not math.isfinite(num(k)): faults.append(k)
        low = num("robot_battery") < LOW_VOLTS
        def pick(src):
            l, a, t, hot = self.cmd.get(src, (0.0, 0.0, -math.inf, False))
            return (l, a, hot) if 0 <= now - t <= 0.3 and math.isfinite(l) and math.isfinite(a) else (0.0, 0.0, False)
        task = pick("task"); want = abs(task[0]) + abs(task[1]) * BASE_RADIUS
        i = _In(now, self.link if math.isfinite(self.link) else now, c["vertical_g"], num("battery_temp"), num("scan"), num("contact") if "contact" in self.need else 0.0, want, 0.0,
                PHASES.index(c["phase"]), c["seatbelt"] or low, self.stop or bool(self.v.get("runstop", False)), self.reset, c["in_dock"], c["dock_locked"], not faults, task[2])
        self.stop = self.reset = False; o = _Out(); self.L.gb_step(self.sup, C.byref(i), C.byref(o)); s = STATES[o.state]
        d = Decision(state=s, reason=o.reason.decode(), alert=bool(o.alert) or bool(faults), return_to_dock=bool(o.return_to_dock), lock_dock=bool(o.lock_dock), arm_allowed=s == "Working", faults=faults)
        if low and d.reason == "seat belt sign" and not c["seatbelt"]: d.reason = "battery low"
        if o.motors:
            l, a, _ = task if s == "Working" else pick("dock"); edge = abs(l) + abs(a) * BASE_RADIUS       # speed of the fastest point on the base
            cap = min(o.max_speed, STRETCH_MAX); k = min(1.0, cap / edge) if edge > 0 else 0.0; d.linear, d.angular = l * k, a * k
        return d
