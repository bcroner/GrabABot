# The arm platform

## What stops it

Each of these stops the arm. It stays stopped until a person runs `reset`, and a reset does not work while the cause is still there.

| Cause | Reaction |
|---|---|
| Emergency stop | Brakes on |
| Contact force above the limit for the move | Brakes on |
| A motor node silent for 0.2 s, or reporting heat, overload, encoder or limit faults | Brakes on |
| The arm more than 0.15 rad from where it should be | Brakes on |
| The planner silent for 0.5 s during a move | Smooth stop along the planned path, then holds |

- A motor node also brakes by itself if the kernel is silent for 0.1 s.
- The gripper keeps its grip through a stop, so nothing is dropped.
- Before moving, the kernel checks the target **and the whole path**: joint limits, floor, reach and the robot's own column. The fastest point on the arm stays under 0.5 m/s.
- **This is software.** A real robot also needs a button that cuts motor power, and a hazard analysis to replace the placeholder limits.

## Telling it what to do

**English.** `do "move all the parcels from the dock to the pallet, then look at the plate"`. It is a small fixed grammar, not a language model. It knows only the items and places in `brain/site.json`, and it asks when a word does not fit. Any sentence containing *stop*, *halt*, *freeze*, *abort* or *emergency* is an emergency stop. Add `--plan-only` to see the tasks without moving.

**JSON, for an AI planner.** `run tasks.json`. It passes the same checks:

```json
{"tasks": [
  {"id": 1, "action": "carry", "item": "tomato", "source": "row 1", "target": "basket"},
  {"id": 2, "action": "look", "source": "plate", "after": [1], "priority": 5}
]}
```

Optional: `source_slot`, `target_slot` (from 0), `attempts` (1 to 5, default 2).

**Several robots.** Repeat `--robot HOST:PORT@X,Y,DEGREES`, with where each one stands on the site. Work goes to a robot that can reach it. Two robots never use the same place at once. If one stops, its places close and the others carry on elsewhere.

## Over a network

The daemon listens to its own computer only. To use a network, both ends need the same key:

```
openssl rand -hex 32 > robot.key && chmod 600 robot.key
./build/grababot_daemon --bind 0.0.0.0 --key-file robot.key
python3 brain/orchestrator.py status --robot 192.168.1.20 --key-file robot.key
```

Frames are signed (HMAC-SHA-256) and numbered, so strangers are ignored and recorded commands do nothing. **They are not encrypted,** and jamming still stops a move.

To run the motor nodes as a separate program: `./build/grababot_nodes`, then `./build/grababot_daemon --nodes 127.0.0.1`.

## Putting it on real hardware

`firmware/actuator_node.cpp` has no operating system calls and no heap. A board port supplies:

1. Sensor readings: position, speed, load, contact, temperature.
2. A PWM output and a brake that holds with the power off.
3. Frames in and out. `firmware/host_nodes.cpp` is the pattern. A CAN-FD bus carries the same 48-byte frames without the signature, so the bus itself must be private.

Then measure and set `ArmLimits` and the link lengths in `core/main.cpp`, `NodeConfig`, and `brain/site.json`. No board port is included, because no board or motor driver has been chosen.

## Known limits

- **No camera.** It goes to stored positions and learns only from the grip whether something was there.
- It does not see people or obstacles. Contact force is the only thing that notices them.
- Two arms close enough to touch are kept apart only by not sharing a named place.
- It does not remember between runs which positions are full.
- The simulated motors exercise the software. They do not predict how a real arm behaves.
- Linux and macOS schedule the 200 Hz loop on a best-effort basis. A late cycle slows the arm down; it does not make it jump.
