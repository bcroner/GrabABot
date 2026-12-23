# Simulated 44-hour shift on BPJ-2H

`sim/shift.cpp` flies virtual robots through the BPJ-2H cabin, controlled by the real `CabinSupervisor` code. Each result is 200 flights with random demand, turbulence and data dropouts.

> **The demand, service times and power use are assumptions.** No robot has been measured. Use this to compare options, not to promise service times.

## Answer: two robots, one dock at each end, about 1 kWh each

![Late jobs](shift_late.png)

| Normal flights, tray of 3 | 1 robot | 2, both docks forward | **2, docks at both ends** |
|---|---|---|---|
| Meal wait, typical / slowest 5% | 7 / 41 min | 7 / 35 min | **6 / 31 min** |
| Meals late (over 20 min) | 16% | 13% | **12%** |
| Drink wait, typical / slowest 5% | 6 / 29 min | 6 / 26 min | **5 / 25 min** |
| Drinks late (over 10 min) | 27% | 24% | **23%** |
| Beds late (over 60 min) | 51% | 44% | **3%** |
| Aisle occupied by a robot | 60% | 60% | **55%** |

- **A second robot barely speeds up meals.** Both robots share one galley and one narrow aisle where they cannot pass. Its real value is finishing chores and being a spare.
- **Docks at both ends matter as much as the second robot.** With both forward, the two mostly get in each other's way.
- **The tray barely matters with two robots,** but it cuts late meals from 27% to 16% with one.

## Bad day

Every bad-day flight has a crew stop at 8 h, severe turbulence at 16 h and an overheated battery on robot 1 after 20 h.

![Bad day](shift_trace.png)

| | 1 robot | 2 robots, docks at both ends |
|---|---|---|
| Meals and drinks never delivered | **153** | 0 (about 1 flight in 70 misses one) |
| Meals late | n/a after failure | 22% |

**One robot is not enough,** because nothing backs it up. The dead robot blocks the aisle until people move it; the simulation assumes 10 minutes. It needs a brake release and wheels that two people can roll.

## Battery

| Capacity, 2 robots | Lowest charge in 200 flights |
|---|---|
| 250 Wh | 6% |
| 500 Wh | 21% |
| 750 Wh | 26% |
| **1,000 Wh** | **29%** |
| 1,500 Wh | 31% |

500 Wh works, and 1 kWh leaves room for aging and for one robot doing all the work. More adds fire risk and weight for almost nothing. This assumes 1 kW charging in the dock. Each robot uses about 7.4 kWh in the whole flight.

## Safety results

- No collisions between robots and no motor power during severe turbulence, in every flight.
- Longest time from the seat belt sign to locked in the dock: **47 seconds.** Someone must accept that delay, or the robot needs a clamp point at every row.
- **The simulation found a flaw, now fixed.** A short data dropout made robots locked in their docks demand a human reset. Resets fell from about 4 to 1.3 per flight.

## What it means for the jet

- **The aisle is the bottleneck.** A robot is in it more than half the time, and it is 20 in wide. The robot must be about 16 in wide or less, and it needs a rule for letting people past. Passengers walking around are not in the simulation, so real waits would be longer.
- Privacy panels at the suites help: the robot may go faster past a closed one.
- Next improvements worth testing: a second small galley aft, or drinks stocked in each suite.

## Assumptions

| | |
|---|---|
| People | 12 passengers, 6 pilots; 3 meals a day each; a drink every 2 hours awake |
| Handling a meal | 2 min at the galley, 75 s at the seat; ovens heat unattended |
| Drink / clearing a tray | 75 s + 45 s / 60 s + 45 s |
| Lavatory / bed | 8 min every 3 h / 7 min, twice per sleep |
| Turbulence | About every 4 h, for 5 min plus 10 min on average |
| Data dropout | About every 20 h |
| Power | 0.5 kW moving, 0.35 working, 0.15 waiting, 0.08 docked |
| Human help | 3 min to reset a stopped robot |

Run `make sim`, then `python3 sim/plot.py`.
