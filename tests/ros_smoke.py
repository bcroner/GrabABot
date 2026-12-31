"""End-to-end test with real ROS 2 and a stand-in for stretch_driver. Needs rclpy.   python3 tests/ros_smoke.py"""
import json, os, subprocess, sys, threading, time
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.executors import MultiThreadedExecutor
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
H = os.path.dirname(os.path.abspath(__file__)); rclpy.init(); n = rclpy.create_node("fake_stretch"); P = lambda T, t, q=1: n.create_publisher(T, t, q)
scan, bat, run, temp, con, cab, plan, dock, stop = P(LaserScan, "/scan_filtered", qos_profile_sensor_data), P(BatteryState, "/battery"), P(Bool, "/is_runstopped"), P(Float32, "/cabin/battery_temp_c"), P(Float32, "/cabin/contact_force_n"), P(String, "/cabin/status"), P(Twist, "/planner/cmd_vel"), P(Twist, "/docking/cmd_vel"), P(Bool, "/cabin/crew_stop", 10)
got = {"cmd": None, "state": None, "halts": 0}
n.create_subscription(Twist, "/stretch/cmd_vel", lambda m: got.update(cmd=m.linear.x), 1); n.create_subscription(String, "/cabin/robot_state", lambda m: got.update(state=json.loads(m.data)), 1)
def halt(_, r): got["halts"] += 1; r.success = True; return r
n.create_service(Trigger, "/stop_the_robot", halt); reset = n.create_client(Trigger, "/cabin/crew_reset")
# A driver whose arm keeps moving after a cancel until /stop_the_robot is called, as the real one does
arm = {"goals": 0, "moving": False, "cancels": 0, "v": None}
def fake_arm(h):
    arm["goals"] += 1; arm["moving"] = True; arm["v"] = list(h.request.trajectory.points[0].velocities); start, t = got["halts"], time.time()
    while time.time() - t < h.request.trajectory.points[0].positions[0]:              # the "position" is how many seconds it takes
        if got["halts"] > start: arm["moving"] = False
        if h.is_cancel_requested: h.canceled(); arm["cancels"] += 1; return FollowJointTrajectory.Result()
        time.sleep(.01)
    arm["moving"] = False; h.succeed(); return FollowJointTrajectory.Result()
d = rclpy.create_node("fake_arm_driver"); ActionServer(d, FollowJointTrajectory, "/stretch_controller/follow_joint_trajectory", fake_arm, cancel_callback=lambda _: CancelResponse.ACCEPT)
dx = MultiThreadedExecutor(num_threads=3); dx.add_node(d); threading.Thread(target=dx.spin, daemon=True).start()
plan_arm = ActionClient(n, FollowJointTrajectory, "/planner/follow_joint_trajectory")
def arm_goal(seconds, joint="joint_lift"):
    g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = [joint]; p = JointTrajectoryPoint(); p.positions = [float(seconds)]; g.trajectory.points = [p]
    f = plan_arm.send_goal_async(g); run_for(.5); assert f.done(); return f.result()
def run_for(s, dist=2.0, belt=False, lidar=True, link=True):
    end = time.time() + s
    while time.time() < end:
        if lidar: scan.publish(LaserScan(range_min=.1, range_max=12., ranges=[dist, 4., float("inf")]))
        bat.publish(BatteryState(voltage=12.6)); run.publish(Bool(data=False)); temp.publish(Float32(data=30.)); con.publish(Float32(data=0.))
        if link: cab.publish(String(data=json.dumps(dict(phase="Cruise", seatbelt=belt, vertical_g=1.0, in_dock=False, dock_locked=False))))
        m = Twist(); m.linear.x = 1.0; plan.publish(m); m = Twist(); m.linear.x = -1.0; dock.publish(m); rclpy.spin_once(n, timeout_sec=.02)
def do_reset(): f = reset.call_async(Trigger.Request()); run_for(.6); assert f.done()
def check(name, ok): print(("ok    " if ok else "FAIL  ") + name, got); assert ok
b = subprocess.Popen([sys.executable, os.path.join(H, "..", "stretch", "bridge_node.py")])
try:
    run_for(4); do_reset(); run_for(.6)
    check("works, clamped to 0.30", got["state"]["state"] == "Working" and abs(got["cmd"] - .30) < 1e-6)
    assert plan_arm.wait_for_server(5.0); run_for(.5); h = arm_goal(.3); r = h.get_result_async(); run_for(.6); check(f"arm goal runs at a capped speed {arm}", h.accepted and r.done() and r.result().status == 4 and arm["v"] == [.10])
    c = arm["goals"]; check("wheels cannot be driven through the arm", not arm_goal(1, "translate_mobile_base").accepted and arm["goals"] == c)
    h = arm_goal(20); r = h.get_result_async(); assert arm["moving"]; c = got["halts"]; run_for(.6, belt=True); check(f"seat belt sign stops the arm {arm}", not arm["moving"] and arm["cancels"] == 1 and got["halts"] > c and r.done() and r.result().status == 6)
    c = arm["goals"]; run_for(.3, belt=True)
    g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = ["joint_lift"]; g.trajectory.points = [JointTrajectoryPoint(positions=[1.])]; f = plan_arm.send_goal_async(g); run_for(.5, belt=True); check("no arm goals while stowing", f.done() and not f.result().accepted and arm["goals"] == c)
    run_for(.6); h = arm_goal(20); h.cancel_goal_async(); run_for(.6); check("the planner's own cancel stops the motors too", not arm["moving"])
    run_for(.6, dist=.6); check("slows near a person", abs(got["cmd"] - .25) < 1e-6)
    run_for(.6, belt=True); check("seat belt sign: heads for the dock", got["state"]["state"] == "Stowing" and got["cmd"] < 0)
    run_for(.6); h = got["halts"]; stop.publish(Bool(data=True)); run_for(.6); check("crew stop halts and latches", got["state"]["state"] == "SafeStop" and got["cmd"] == 0 and got["halts"] == h + 1)
    do_reset(); check("crew reset", got["state"]["state"] == "Working")
    run_for(1.0, lidar=False); check("lidar unplugged", got["cmd"] == 0 and "scan" in got["state"]["faults"])
    do_reset(); run_for(1.6, link=False); check("aircraft data lost", got["cmd"] == 0 and got["state"]["reason"] == "aircraft data lost")
    print("ROS 2 end-to-end test passed")
finally: b.terminate(); b.wait(10); dx.shutdown(); n.destroy_node(); rclpy.try_shutdown()
