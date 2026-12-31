# GrabABot

**Universal Autonomous Labor & Robotics Fleet Platform**

GrabABot is an open-source, deterministic robotics control and fleet orchestration framework built to automate physical and cognitive labor across industrial, domestic, agricultural, and culinary domains.

**Status: complete and tested in simulation.** It has not moved a real robot. The motors, limits and forces are placeholders until an arm is chosen. There is no AGI in it, but there is a checked place to plug one in.

## Try it

Needs CMake, a C++20 compiler and Python 3.9 or newer. No Python packages.

```
make platform                      # build and test
./build/grababot_daemon            # terminal 1: one robot with simulated motors
python3 brain/orchestrator.py do "harvest 2 tomatoes from row 1 into the basket, then look at the plate"
python3 brain/orchestrator.py stop
python3 brain/orchestrator.py reset
```

## Architecture

```mermaid
flowchart TD
    A[Python Fleet & Task Orchestrator<br/>brain/] -->|Signed UDP command, 50 Hz heartbeat| B[C++20 Kinematics & Safety Kernel<br/>core/, 200 Hz]
    B -->|Setpoints: 48-byte CAN-FD or UDP frames| C[Actuator & Gripper Nodes<br/>firmware/, 1 kHz]
    C -->|Encoder, load, contact, temperature| B
    B -->|Measured state| A
```

Planned hardware: VENTUNO Q as the planner host, STM32H5F5 as the co-processor, ESP32 or RISC-V boards at the motors. None of it has been tried yet. [What a board port needs](docs/PLATFORM.md#putting-it-on-real-hardware).

## Components
- **`core/` & `include/`**: 6-DOF inverse kinematics, trajectory planner, control loop, safety stops and the UDP bridge.
- **`brain/`**: plain-English dispatcher, task graph, and a scheduler that shares work between robots.
- **`firmware/`**: closed-loop motor and gripper node, and a simulator that runs seven of them.
- **`aircrew/`, `stretch/`, `sim/`, `mockup/`**: the cabin-crew robot for BPJ-2H. See [AIRCREW](docs/AIRCREW.md), [STRETCH](docs/STRETCH.md), [SHIFT_SIM](docs/SHIFT_SIM.md) and [MOCKUP](docs/MOCKUP.md).

[docs/PLATFORM.md](docs/PLATFORM.md) covers safety behavior, several robots, network keys, the JSON task format and known limits.

## License
Licensed under the **GNU Affero General Public License v3.0 or later** (`AGPL-3.0-or-later`). See [LICENSE](LICENSE) for details.
