#!/usr/bin/env python3
"""ROS 2 node between a planner and Hello Robot's stretch_driver.

Planner -> /planner/cmd_vel, /docking/cmd_vel -> this node -> /stretch/cmd_vel -> stretch_driver
Start stretch_driver in navigation mode first. See docs/STRETCH.md.
"""
import json, os, sys, time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gate import Gate, nearest

class Bridge(Node):
    def __init__(self):
        super().__init__("grababot_bridge"); self.declare_parameter("contact_sensor", True)
        g = self.g = Gate(self.get_parameter("contact_sensor").value); now = time.monotonic; self.last = None; self.hot = False; S = self.create_subscription
        S(LaserScan, "/scan_filtered", lambda m: g.sample("scan", nearest(m.ranges, m.range_min, m.range_max), now()), qos_profile_sensor_data)
        S(BatteryState, "/battery", lambda m: g.sample("robot_battery", m.voltage, now()), 1)
        S(Bool, "/is_runstopped", lambda m: g.sample("runstop", m.data, now()), 1)
        S(Float32, "/cabin/battery_temp_c", lambda m: g.sample("battery_temp", m.data, now()), 1)
        S(Float32, "/cabin/contact_force_n", lambda m: g.sample("contact", m.data, now()), 1)
        S(String, "/cabin/status", lambda m: g.cabin(m.data, now()) or self.get_logger().warn("bad /cabin/status ignored"), 1)
        S(Bool, "/planner/carrying_hot", lambda m: setattr(self, "hot", m.data), 1)
        S(Bool, "/cabin/crew_stop", lambda m: m.data and setattr(g, "stop", True), 10)
        S(Twist, "/planner/cmd_vel", lambda m: g.propose("task", m.linear.x, m.angular.z, now(), self.hot), 1)
        S(Twist, "/docking/cmd_vel", lambda m: g.propose("dock", m.linear.x, m.angular.z, now()), 1)
        self.create_service(Trigger, "/cabin/crew_reset", self.on_reset)
        self.cmd = self.create_publisher(Twist, "/stretch/cmd_vel", 1); self.out = self.create_publisher(String, "/cabin/robot_state", 1)
        self.halt = self.create_client(Trigger, "/stop_the_robot"); self.create_timer(0.05, self.tick)
    def on_reset(self, _, r): self.g.reset = True; r.success = True; r.message = "reset requested; it clears only if the cause is gone"; return r
    def tick(self):
        d = self.g.step(time.monotonic()); m = Twist(); m.linear.x, m.angular.z = d.linear, d.angular; self.cmd.publish(m)
        self.out.publish(String(data=json.dumps(d.__dict__)))
        # stop_the_robot, not /runstop: runstop lets the wheels roll freely, and a cabin floor is rarely level
        if d.state in ("SafeStop", "Isolated") and self.last != d.state and self.halt.service_is_ready(): self.halt.call_async(Trigger.Request())
        if d.state != self.last: self.get_logger().info(f"{d.state}: {d.reason} {d.faults or ''}"); self.last = d.state

def main():
    rclpy.init(); n = Bridge()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass      # stretch_driver stops the base 0.5 s after commands end
    finally: n.destroy_node(); rclpy.try_shutdown()
if __name__ == "__main__": main()
