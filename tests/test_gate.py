"""Run: python3 tests/test_gate.py   (after `make lib`)"""
import json, math, os, random, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "stretch"))
from gate import *
def ready(g, t, **k):
    g.sample("scan", k.pop("scan", 2.0), t); g.sample("battery_temp", k.pop("temp", 30.0), t); g.sample("robot_battery", k.pop("volts", 12.6), t); g.sample("runstop", k.pop("runstop", False), t); g.sample("contact", k.pop("contact", 0.0), t)
    g.cabin(json.dumps({"phase": "Cruise", "seatbelt": False, "vertical_g": 1.0, "in_dock": False, "dock_locked": False, **k}), t)
def edge(d): return abs(d.linear) + abs(d.angular) * BASE_RADIUS
def go(g, t, l=5.0, a=0.0, src="task", hot=False, **k): ready(g, t, **k); g.propose(src, l, a, t, hot); return g.step(t)

d = go(Gate(), 1); assert d.state == "Working" and abs(d.linear - .30) < 1e-9 and d.arm_allowed
assert abs(edge(go(Gate(), 1, l=1, a=4)) - .30) < 1e-9 and go(Gate(), 1, l=-1).linear < 0            # turning counts; direction is kept
assert go(Gate(), 1, scan=.5).linear == .25 and go(Gate(), 1, hot=True).linear == .25
assert go(Gate(), 1, l=float("nan")).linear == 0
assert Gate().step(1).linear == 0                                                                    # nothing received yet
for k in ("scan", "battery_temp", "robot_battery", "runstop", "contact"):                              # each missing sensor stops it
    g = Gate(); ready(g, 1); del g.t[k]; g.propose("task", .2, 0, 1); d = g.step(1); assert d.state == "SafeStop" and k in d.faults, k
g = Gate(); go(g, 1); g.propose("task", .2, 0, 1.6); assert g.step(1.6).state == "SafeStop"            # stale lidar
g = Gate(); go(g, 1); assert g.step(1.4).linear == 0                                                 # stale planner command: zero, no fault
d = go(Gate(), 1, seatbelt=True); assert d.state == "Stowing" and d.linear == 0 and not d.arm_allowed  # the task planner is ignored on the way home
assert go(Gate(), 1, src="dock", seatbelt=True).linear == .30
d = go(Gate(), 1, src="dock", volts=11.0); assert d.reason == "battery low" and d.linear > 0
g = Gate(); assert go(g, 1, runstop=True).state == "SafeStop" and go(g, 1.05).state == "SafeStop"; g.reset = True; assert go(g, 1.1).state == "Working"
g = Gate(); assert go(g, 1, temp=61.0).state == "Isolated"; g.reset = True; assert go(g, 2).state == "Isolated"
assert go(Gate(), 1, src="dock", phase="Evacuation").linear == 0
for bad in ("", "[]", "{}", '{"phase":"Cruise"}', '{"phase":"Lunch","seatbelt":false,"vertical_g":1,"in_dock":false,"dock_locked":false}', '{"phase":"Cruise","seatbelt":0,"vertical_g":1,"in_dock":false,"dock_locked":false}'): assert not Gate().cabin(bad, 1), bad
assert math.isnan(nearest([float("inf"), 0.0, float("nan")], .1, 12)) and nearest([.05, 3, 2], .1, 12) == 2
one = [([0.5], [])]
assert check_arm_goal(["joint_lift"], one) == ("", [[0.10]]) and check_arm_goal(["joint_lift", "joint_wrist_yaw"], [([.5, 1], [9, -.2])]) == ("", [[.10, .2]])
for names, pts in ((["translate_mobile_base"], one), (["rotate_mobile_base"], one), (["joint_mobile_base_translation"], one), (["position"], one), ([], one), (["joint_lift"], []), (["joint_lift", "joint_lift"], [([1, 1], [])]),
                   (["joint_lift"], [([1, 2], [])]), (["joint_lift"], [([float("nan")], [])]), (["joint_lift"], [([1], [float("inf")])]), (["joint_lift"], [([1], [1, 1])])): assert check_arm_goal(names, pts)[0], names
R = random.Random(5); moved = 0
for _ in range(300):
    g = Gate(); t = 0
    for _ in range(100):
        t += .05; k = dict(scan=R.choice([.3, .9, 1.1, 5, float("nan")] + [2] * 20), temp=R.choice([30] * 40 + [55, 65]), volts=R.choice([12.5] * 20 + [11]), runstop=R.random() < .01, contact=R.choice([0] * 40 + [90]), seatbelt=R.random() < .05, vertical_g=R.choice([1] * 20 + [1.3, 1.9]), phase=R.choice(["Cruise"] * 20 + PHASES)); g.reset = R.random() < .3
        near = k["scan"] < 1; stop = k["runstop"] or k["phase"] == "Evacuation" or k["temp"] > 60 or k["contact"] > 65 or math.isnan(k["scan"]); src = R.choice(["task", "dock"]); d = go(g, t, R.uniform(-3, 3), R.uniform(-9, 9), src, **k)
        assert edge(d) <= .30 + 1e-9 and (not near or edge(d) <= .25 + 1e-9) and not (stop and edge(d)) and not (k["seatbelt"] and d.arm_allowed); moved += edge(d) > 0
assert moved > 3000
print(f"gate: all checks passed, including 30,000 random steps ({moved} with motion)")
