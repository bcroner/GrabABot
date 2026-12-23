# GrabABot cabin crew for BPJ-2H

The first customer is the [BPJ-2H](https://github.com/bcroner/BriansPrivateJets) round-the-world jet: two robots serving 12 passengers and 6 human pilots.

**Status: software prototype.** There is no robot hardware, no AGI, and no approval to carry this on an aircraft.

## How it is split

| Part | Role | Trust |
|---|---|---|
| `ITaskPlanner` | Any AI, including a future AGI. Chooses tasks and proposes motion. | None. Every proposal is checked. |
| `CabinSupervisor` | Small, fixed rules. Decides whether motors run, how fast, how hard. | This is what gets tested and certified. |
| Hardware stop | Button that cuts motor power, separate from all software | Required, not in this repo |

**The robot has no connection to the flight controls.** It receives flight phase, seat belt sign and acceleration, one way.

## Rules

- Moves only when parked or in smooth cruise. Otherwise it returns to its dock and locks.
- 0.8 m/s and 80 N at most; 0.25 m/s and 40 N within 1 m of a person or carrying something hot.
- Any crew member can stop it. It stays stopped until a human resets it.
- Lost aircraft data for 1 second, a bad sensor or unexpected contact: stop.
- Evacuation or severe turbulence: brakes on, clamp in place.
- Battery at 50 °C: return to dock. At 60 °C: disconnect for the rest of the flight and alert the crew.

The numbers are placeholders until a hazard analysis and tests set them.

## Jobs

Good first jobs: meals and drinks, cleaning, stocking, carrying, checking on supplies.
Not yet: medical care, firefighting, opening exits, leading an evacuation. Humans do those.

## Before it flies

1. Hazard analysis covering a robot that blocks the aisle or an exit, or breaks loose.
2. Dock and floor track strong enough for emergency landing loads. At 9 g forward, a 160 lb robot pulls with 1,440 lb.
3. Battery fire containment and testing (RTCA DO-311A is the usual standard).
4. Certified software process for the supervisor (RTCA DO-178C). The code here has not been through one.
5. Radio and electrical interference tests (RTCA DO-160).
6. Long ground trials in a cabin mock-up, then flights with no passengers.

Build and test with `make`.
