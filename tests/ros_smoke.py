"""End-to-end test with real ROS 2 and a stand-in for stretch_driver. Needs rclpy.   python3 tests/ros_smoke.py"""
import json, os, subprocess, sys, time
import rclpy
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
    run_for(.6, dist=.6); check("slows near a person", abs(got["cmd"] - .25) < 1e-6)
    run_for(.6, belt=True); check("seat belt sign: heads for the dock", got["state"]["state"] == "Stowing" and got["cmd"] < 0)
    run_for(.6); h = got["halts"]; stop.publish(Bool(data=True)); run_for(.6); check("crew stop halts and latches", got["state"]["state"] == "SafeStop" and got["cmd"] == 0 and got["halts"] == h + 1)
    do_reset(); check("crew reset", got["state"]["state"] == "Working")
    run_for(1.0, lidar=False); check("lidar unplugged", got["cmd"] == 0 and "scan" in got["state"]["faults"])
    do_reset(); run_for(1.6, link=False); check("aircraft data lost", got["cmd"] == 0 and got["state"]["reason"] == "aircraft data lost")
    print("ROS 2 end-to-end test passed")
finally: b.terminate(); b.wait(10); n.destroy_node(); rclpy.try_shutdown()
