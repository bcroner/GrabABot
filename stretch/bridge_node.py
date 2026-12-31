#!/usr/bin/env python3
"""ROS 2 node between a planner and Hello Robot's stretch_driver.

Planner -> /planner/cmd_vel, /docking/cmd_vel          -> this node -> /stretch/cmd_vel -> stretch_driver
Planner -> /planner/follow_joint_trajectory (arm goal) -> this node -> /stretch_controller/follow_joint_trajectory
Start stretch_driver in navigation mode first. See docs/STRETCH.md.
"""
import json, os, sys, threading, time
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gate import Gate, check_arm_goal, nearest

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
        # Arm goals. They run in their own threads, so a slow driver never delays the safety tick above.
        self.arm_ok = False; self.arm = None; self.arm_lock = threading.Lock(); group = ReentrantCallbackGroup()
        self.driver = ActionClient(self, FollowJointTrajectory, "/stretch_controller/follow_joint_trajectory", callback_group=group)
        self.server = ActionServer(self, FollowJointTrajectory, "/planner/follow_joint_trajectory", self.run_arm, goal_callback=self.want_arm, cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
    def refuse(self, why): self.get_logger().warn(f"arm goal refused: {why}"); return GoalResponse.REJECT
    def want_arm(self, goal):
        why, _ = check_arm_goal(goal.trajectory.joint_names, [(p.positions, p.velocities) for p in goal.trajectory.points])
        if why or goal.multi_dof_trajectory.points: return self.refuse(why or "wheel trajectories are not allowed here")
        if not self.arm_ok: return self.refuse("the safety rules do not allow the arm to move now")
        if not self.driver.server_is_ready(): return self.refuse("stretch_driver is not running")
        with self.arm_lock:
            if self.arm is not None: return self.refuse("the last arm goal is still running")
            self.arm = {"stop": False}
        return GoalResponse.ACCEPT
    def run_arm(self, handle):
        mine = self.arm; R = FollowJointTrajectory.Result; res = R(); res.error_code = R.INVALID_GOAL
        def wait(f, s=None):                                  # waits without holding up the executor's other threads
            end = None if s is None else time.monotonic() + s
            while not f.done() and rclpy.ok() and (end is None or time.monotonic() < end): time.sleep(0.01)
            return f.done()
        try:
            goal = handle.request; _, speeds = check_arm_goal(goal.trajectory.joint_names, [(p.positions, p.velocities) for p in goal.trajectory.points])
            for p, v in zip(goal.trajectory.points, speeds): p.velocities = v; p.accelerations = []
            # A new arm goal makes stretch_driver forget an earlier stop, so permission is checked again right before sending.
            if not self.arm_ok or mine["stop"]: res.error_string = "stopped by the safety rules"; handle.abort(); return res
            sent = self.driver.send_goal_async(goal)
            if not wait(sent, 2.0): mine["stop"] = True; self.halt_arm(); res.error_string = "stretch_driver did not answer"; handle.abort(); return res
            g = sent.result()
            if not g.accepted: res.error_string = "stretch_driver refused the goal"; handle.abort(); return res
            result = g.get_result_async(); asked = False
            while not result.done() and rclpy.ok():
                if (mine["stop"] or handle.is_cancel_requested) and not asked:
                    asked = True; end = time.monotonic() + 2.0; g.cancel_goal_async(); self.halt_arm()     # cancelling alone does not stop the motors in the driver
                if asked and time.monotonic() > end: break
                time.sleep(0.01)
            if mine["stop"]: self.halt_arm(); res.error_string = "stopped by the safety rules"; handle.abort(); return res
            if handle.is_cancel_requested: res.error_string = "cancelled"; handle.canceled(); return res
            if not result.done(): handle.abort(); return res
            out = result.result(); (handle.succeed if out.status == GoalStatus.STATUS_SUCCEEDED else handle.abort)(); return out.result
        finally:
            with self.arm_lock: self.arm = None
    def halt_arm(self):
        if self.halt.service_is_ready(): self.halt.call_async(Trigger.Request())
    def on_reset(self, _, r): self.g.reset = True; r.success = True; r.message = "reset requested; it clears only if the cause is gone"; return r
    def tick(self):
        d = self.g.step(time.monotonic()); m = Twist(); m.linear.x, m.angular.z = d.linear, d.angular; self.cmd.publish(m)
        self.arm_ok = d.arm_allowed; a = self.arm
        if a is not None and not d.arm_allowed and not a["stop"]: a["stop"] = True; self.halt_arm()
        self.out.publish(String(data=json.dumps(d.__dict__)))
        # stop_the_robot, not /runstop: runstop lets the wheels roll freely, and a cabin floor is rarely level
        if d.state in ("SafeStop", "Isolated") and self.last != d.state and self.halt.service_is_ready(): self.halt.call_async(Trigger.Request())
        if d.state != self.last: self.get_logger().info(f"{d.state}: {d.reason} {d.faults or ''}"); self.last = d.state

def main():
    rclpy.init(); n = Bridge(); ex = MultiThreadedExecutor(num_threads=4); ex.add_node(n)
    try: ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException): pass      # stretch_driver stops the base 0.5 s after commands end
    finally: n.destroy_node(); rclpy.try_shutdown()
if __name__ == "__main__": main()
