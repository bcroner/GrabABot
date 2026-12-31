# GrabABot

**Universal Autonomous Labor & Robotics Fleet Platform**

GrabABot is an open-source, deterministic robotics control and fleet orchestration framework built to automate physical and cognitive labor across industrial, domestic, agricultural, and culinary domains.

## Architecture

```mermaid
flowchart TD
    A[Python Fleet & Task Orchestrator<br/>VENTUNO Q Edge-AI Host] -->|UDP / Binary Control Frame| B[C++20 Deterministic Kinematics & Safety Kernel<br/>STM32H5F5 Co-Processor Bridge]
    B -->|CAN-FD / Wi-Fi UDP Sync| C[ESP32 / RISC-V Actuator & Gripper Nodes]
    C -->|Force-Torque & Encoder Telemetry| B
```

## Components
- **`core/` & `include/`**: C++20 real-time 6-DOF inverse kinematics, trajectory planner, and hardware safety watchdog.
- **`brain/`**: Python autonomous labor task graph scheduler and natural-language-to-action dispatcher.
- **`firmware/`**: Embedded C++20 closed-loop motor/gripper controller for ESP32 and RISC-V nodes.

## License
Licensed under the **GNU Affero General Public License v3.0 or later** (`AGPL-3.0-or-later`). See [LICENSE](LICENSE) for details.
