# Cabin mock-up

A full-size piece of the BPJ-2H cabin: galley, robot dock, one complete suite, and the far side of the aisle. It is 13 ft 4 in long.

![Plan](../mockup/plan.png)

- **Drawings:** [mockup_drawings.pdf](../mockup/mockup_drawings.pdf). **Cut list:** [cut_list.csv](../mockup/cut_list.csv). **3D:** [mockup.step](../mockup/mockup.step).
- To change a size, edit the top of `mockup/build.py` and rerun it.

## The aisle is the point

Hold **20.4 in** to within 1/8 in everywhere. A Stretch 3 turning in place clears each side by only **0.87 in.** Its arm reaches about 17 in past the aisle edge, so the table sits right against the aisle.

## Materials

- 10 sheets of 3/4 in plywood, 4 × 8 ft (about 500 lb of finished parts)
- 1 1/4 in wood screws; about 80 steel corner brackets, 2 in
- Foam edging for every edge facing the aisle
- 2 ratchet straps or floor anchors per wall line, so nothing tips
- Flat floor, at least 18 × 10 ft

## Build

1. Cut to the sheet layouts. Cut the three 12 in squares corner to corner for the wall feet; one triangle is spare.
2. Assemble the two galley boxes, then the seat box, then the table.
3. Tape two lines on the floor, 20.4 in apart. Stand everything outside the lines.
4. Screw a triangular foot behind each left wall where shown. Join neighboring pieces with brackets.
5. Check the aisle width every 12 in. Pad the edges. Push hard on every wall at the top; if it moves, anchor it.

Plywood is not safe to climb on, and the walls are not railings.

## What to measure

Time each job at least 20 times and record every run, including failures. These replace guesses in `sim/shift.cpp`.

| Job | Guess now |
|---|---|
| Load one meal at the galley | 120 s |
| Load one drink | 75 s |
| Hand over a meal / a drink | 75 s / 45 s |
| Clear a tray / unload it | 60 s / 45 s |
| Dock and lock from the suite, after the seat belt sign | 47 s at worst in the full cabin |
| Battery used per hour: docked, waiting, working, moving | see `docs/STRETCH.md` |
| Drops, spills, touches of the wall | not modelled |

**Tilt test.** Raise one edge of the 48 in tilt board by 2.5 in, which makes 3 degrees. Put the robot on it, block the low edge, and check that it holds still when stopped. Then press runstop and see whether it rolls.

Start with an empty aisle and one person on the runstop. Add an adult volunteer only after every stop test in `docs/STRETCH.md` passes.
