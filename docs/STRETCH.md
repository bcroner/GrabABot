# Running the GrabABot safety layer on Hello Robot Stretch 3

**Status: tested in software only.** The bridge ran on real ROS 2 Humble against a stand-in for the robot. It has never moved a real Stretch.

## Read this before buying

**A stock Stretch 3 can develop this system. It cannot do the 44-hour job.** Simulated with its published speed, battery and charger:

| Two Stretch 3 robots | Meals late | Orders never delivered | Meals late if one fails |
|---|---|---|---|
| **Stock:** 216 Wh lead-acid, 84 W charger | **76%** | **42 per flight** | 66% of those delivered; 119 never arrive |
| 500 Wh pack, 250 W charger | 13% | 0 | 44% |
| **1,000 Wh pack, 500 W charger** | **13%** | **0** | **16%** |

Its speed is fine. Its charger is the problem. For short tests on the ground, plug it in between runs. Power use is estimated from the published 2 to 5 hour runtime. Run `./shift --stretch` to repeat this.

- Sources: [datasheet](https://www.scribd.com/document/1050427519/Stretch-3-Datasheet-2-2024), [battery guide](http://docs-arch.hello-robot.com/0.3/hardware/battery_maintenance_guide_se3/), [hardware guide](https://docs-arch.hello-robot.com/0.3/hardware/hardware_guide_stretch_3/).
- Changing the battery pack is work for Hello Robot or a qualified battery engineer.
- The arm lifts 2 kg, but the base carries 10 kg and has threaded holes for a tray. So three meals fit on a base-mounted tray.

## How it fits together

    planner (any AI)  -> /planner/cmd_vel  \
    docking program   -> /docking/cmd_vel  -> bridge_node.py -> /stretch/cmd_vel -> stretch_driver
    sensors, aircraft -> see below         /        |
                                              CabinSupervisor (C++)

The planner never talks to the wheels. The bridge clamps speed to 0.30 m/s, or 0.25 m/s near anything the lidar sees, counting turning speed too.

| Topic | Type | From |
|---|---|---|
| `/scan_filtered`, `/battery`, `/is_runstopped` | standard | Stretch's own drivers |
| `/cabin/status` | String, JSON: `phase`, `seatbelt`, `vertical_g`, `in_dock`, `dock_locked` | aircraft simulator, at least 2 per second |
| `/cabin/battery_temp_c` | Float32 | **a sensor you add** |
| `/cabin/contact_force_n` | Float32 | **a bumper you add** |
| `/cabin/crew_stop`, `/planner/carrying_hot` | Bool | crew button, planner |
| `/cabin/crew_reset` | Trigger service | crew |
| `/cabin/robot_state` | String, JSON | output: state, reason, faults, `arm_allowed` |

If any required input is missing, late or not a number, the robot stops until a person resets it.

## Problems found in the real driver

1. **No battery temperature.** `stretch_driver` always reports it as invalid. The overheating rule needs an added sensor, and the bridge refuses to run without one.
2. **Runstop lets the wheels roll.** Stretch's red-button stop makes the base free to push. On a cabin floor that slopes in flight, a stopped robot could roll away. The bridge uses `/stop_the_robot` instead, which holds position. A person can still press runstop. **A flying robot needs a real parking brake or floor clamp.**
3. **The arm is not controlled by the bridge.** Arm commands go to the driver by another path. The bridge stops all joints once on a fault and publishes `arm_allowed`, but nothing forces the planner to obey it. **Keep people out of arm's reach during tests** until this is closed.

The bridge does not avoid obstacles. That is the planner's or Nav2's job.

## First run

On the robot, with its wheels off the ground:

    make lib && python3 tests/test_gate.py && python3 tests/ros_smoke.py
    ros2 launch stretch_core stretch_driver.launch.py mode:=navigation
    ros2 launch stretch_core rplidar.launch.py
    python3 stretch/bridge_node.py

Without a bumper, add `--ros-args -p contact_sensor:=false`. Do that only with nobody in the aisle. **Do not run `ros_smoke.py` while the real driver is running.**

Then, one at a time: unplug the lidar, stop the aircraft messages, press the crew stop, kill the bridge. The wheels must stop each time. Killing the bridge relies on the driver's own 0.5 s timeout.
