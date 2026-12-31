"""Work as a graph of tasks, and the scheduler that shares it between robots.

A graph can come from the plain-English dispatcher, from a JSON file, or from any AI that writes that JSON.
All three pass the same checks here, and every motion is checked again by the kernel.
"""

import json
import math
import threading
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Set

from .link import RobotError, RobotLink, RobotStopped

DOWN = (0.0, -math.pi / 2, 0.0)
PENDING, RUNNING, DONE, FAILED, SKIPPED = "pending", "running", "done", "failed", "skipped"
ACTIONS = ("carry", "look")


class PlanError(ValueError):
    """The request makes no sense for this site. The message is written for the person who asked."""


@dataclass
class Item:
    grip_n: float
    carry_m_s: float = 0.25


@dataclass
class Place:
    slots: List[List[float]]                       # tool-tip positions on the site, in metres
    sector: str = "general"


class Site:
    """What exists around the robot: named items and named places. See brain/site.json."""

    def __init__(self, data: dict) -> None:
        try:
            self.items = {n: Item(float(d["grip_n"]), float(d.get("carry_m_s", 0.25))) for n, d in data["items"].items()}
            self.places: Dict[str, Place] = {}
            for name, d in data["places"].items():
                x, y, z = map(float, d["xyz"])
                across, along = d.get("grid", [1, 1])
                dx, dy = d.get("spacing_m", [0.0, 0.0])
                self.places[name] = Place([[x + i * dx, y + j * dy, z] for j in range(along) for i in range(across)], d.get("sector", "general"))
            self.hover_m = float(data.get("hover_m", 0.12))
            self.aliases = {str(k): str(v) for k, v in data.get("aliases", {}).items()}
        except (KeyError, TypeError, ValueError, AttributeError) as e:
            raise PlanError(f"The site file is not valid: {e!r}") from e
        numbers = [i.grip_n for i in self.items.values()] + [i.carry_m_s for i in self.items.values()] + [self.hover_m]
        if not all(math.isfinite(v) and v > 0 for v in numbers) or not all(math.isfinite(c) for p in self.places.values() for s in p.slots for c in s):
            raise PlanError("The site file has a number that is zero, negative or not finite.")
        for alias, target in self.aliases.items():
            if target not in self.items and target not in self.places:
                raise PlanError(f"The site file says '{alias}' means '{target}', which does not exist.")

    @classmethod
    def load(cls, path: str) -> "Site":
        with open(path, encoding="utf-8") as f:
            return cls(json.load(f))


@dataclass
class Task:
    id: int
    action: str                                    # "carry" or "look"
    source: str = ""                               # place to take from, or to look at
    source_slot: int = 0
    item: str = ""
    target: str = ""
    target_slot: int = 0
    after: List[int] = field(default_factory=list)
    priority: int = 0                              # higher first
    attempts: int = 2                              # tries at picking it up
    state: str = PENDING
    robot: str = ""
    note: str = ""
    cannot_reach: Set[str] = field(default_factory=set)      # robots that have ruled themselves out

    def __str__(self) -> str:
        if self.action == "look":
            return f"look at {self.source}"
        return f"carry {self.item} from {self.source} #{self.source_slot + 1} to {self.target} #{self.target_slot + 1}"


class TaskGraph:
    def __init__(self, site: Site, tasks: List[Task]) -> None:
        self.site, self.tasks = site, {t.id: t for t in tasks}
        if len(self.tasks) != len(tasks):
            raise PlanError("Two tasks have the same id.")
        filled: Set[tuple] = set()
        for t in tasks:
            if t.action not in ACTIONS:
                raise PlanError(f"Task {t.id}: unknown action '{t.action}'. Known: {', '.join(ACTIONS)}.")
            if type(t.id) is not int or not 0 < t.id < 2**32 or type(t.priority) is not int or type(t.attempts) is not int or not 1 <= t.attempts <= 5:
                raise PlanError(f"Task {t.id}: ids must be positive whole numbers, priority a whole number, and attempts 1 to 5.")
            for place, slot in ((t.source, t.source_slot), (t.target, t.target_slot)) if t.action == "carry" else ((t.source, 0),):
                if place not in site.places:
                    raise PlanError(f"Task {t.id}: there is no place called '{place}'.")
                if type(slot) is not int or not 0 <= slot < len(site.places[place].slots):
                    raise PlanError(f"Task {t.id}: '{place}' has only {len(site.places[place].slots)} position(s).")
            if t.action == "carry":
                if t.item not in site.items:
                    raise PlanError(f"Task {t.id}: there is no item called '{t.item}'.")
                if t.source == t.target:
                    raise PlanError(f"Task {t.id}: '{t.source}' is both the start and the end.")
                if (t.target, t.target_slot) in filled:
                    raise PlanError(f"Task {t.id}: something is already going to {t.target} #{t.target_slot + 1}.")
                filled.add((t.target, t.target_slot))
            for a in t.after:
                if a not in self.tasks:
                    raise PlanError(f"Task {t.id} waits for task {a}, which does not exist.")
        done: Set[int] = set()
        while len(done) < len(self.tasks):
            free = [i for i, t in self.tasks.items() if i not in done and all(a in done for a in t.after)]
            if not free:
                raise PlanError("Some tasks wait for each other in a circle: " + ", ".join(str(i) for i in self.tasks if i not in done))
            done.update(free)

    @classmethod
    def from_json(cls, site: Site, text: str) -> "TaskGraph":
        """{"tasks": [{"id": 1, "action": "carry", "item": ..., "source": ..., "target": ..., "after": []}]}"""
        allowed = {"id", "action", "source", "source_slot", "item", "target", "target_slot", "after", "priority", "attempts"}
        try:
            rows = json.loads(text)["tasks"]
            for r in rows:
                if set(r) - allowed:
                    raise PlanError(f"Unknown field: {', '.join(sorted(set(r) - allowed))}.")
            return cls(site, [Task(**r) for r in rows])
        except (KeyError, TypeError, json.JSONDecodeError) as e:
            raise PlanError(f"The task file is not valid: {e}") from e

    def counts(self) -> Dict[str, int]:
        out: Dict[str, int] = {}
        for t in self.tasks.values():
            out[t.state] = out.get(t.state, 0) + 1
        return out


@dataclass
class Robot:
    link: RobotLink
    sectors: Optional[Set[str]] = None             # None: works anywhere
    base: tuple = (0.0, 0.0, 0.0)                  # where it stands on the site: x, y in metres, heading in radians
    out_of_service: str = ""

    def from_site(self, p) -> tuple:
        dx, dy, c, s = p[0] - self.base[0], p[1] - self.base[1], math.cos(self.base[2]), math.sin(self.base[2])
        return (c * dx + s * dy, c * dy - s * dx, p[2])

    def can_do(self, t: Task, site: Site) -> bool:
        if self.link.name in t.cannot_reach:
            return False
        places = [p for p in (t.source, t.target) if p]
        return self.sectors is None or all(site.places[p].sector in self.sectors for p in places)


class OutOfReach(Exception):
    """This robot cannot reach every position of the task. Found out before anything moves."""


class Scheduler:
    """One thread per robot. Two robots never work at the same place at the same time."""

    def __init__(self, graph: TaskGraph, robots: List[Robot], log: Callable[[str], None] = print) -> None:
        self.g, self.robots, self.log = graph, robots, log
        self._cv = threading.Condition()
        self._places: Set[str] = set()
        self._halt = False

    def halt(self) -> None:
        """Emergency stop, every robot. Safe from any thread or a signal handler's follow-up."""
        self._halt = True
        for r in self.robots:
            try:
                r.link.estop()
            except RobotError as e:
                self.log(f"{r.link.name}: EMERGENCY STOP NOT CONFIRMED ({e}). Cut its power.")

    def run(self) -> bool:
        threads = [threading.Thread(target=self._work, args=(r,), daemon=True) for r in self.robots]
        for t in threads:
            t.start()
        try:
            for t in threads:
                while t.is_alive():
                    t.join(0.2)
        except KeyboardInterrupt:
            self.log("Stopping every robot.")
            self.halt()
            for t in threads:
                t.join(5)
        for t in self.g.tasks.values():
            if t.state == PENDING:
                t.state, t.note = SKIPPED, "stopped" if self._halt else "no robot left that can do it"
        return all(t.state == DONE for t in self.g.tasks.values())

    # ---- internals
    def _skip_dependants(self) -> None:
        changed = True
        while changed:
            changed = False
            for t in self.g.tasks.values():
                bad = [a for a in t.after if self.g.tasks[a].state in (FAILED, SKIPPED)]
                if t.state == PENDING and bad:
                    t.state, t.note, changed = SKIPPED, f"task {bad[0]} was not done", True

    def _take(self, r: Robot) -> Optional[Task]:
        with self._cv:
            while not self._halt:
                able = [t for t in self.g.tasks.values() if t.state in (PENDING, RUNNING) and r.can_do(t, self.g.site)]
                if not able:                       # a running task still counts: its robot may hand it back
                    return None
                mine = [t for t in able if t.state == PENDING]
                ready = [t for t in mine if all(self.g.tasks[a].state == DONE for a in t.after) and not self._places & {t.source, t.target}]
                if ready:
                    t = min(ready, key=lambda t: (-t.priority, t.id))
                    t.state, t.robot = RUNNING, r.link.name
                    self._places |= {t.source, t.target} - {""}
                    return t
                if not any(t.state == RUNNING for t in self.g.tasks.values()):
                    return None                    # waiting for work that no robot can do
                self._cv.wait(0.5)
            return None

    def _work(self, r: Robot) -> None:
        try:
            r.link.wait_ready()
        except RobotError as e:
            r.out_of_service = str(e)
            self.log(f"{r.link.name}: out of service. {e}")
            with self._cv:
                self._cv.notify_all()
            return
        while (t := self._take(r)) is not None:
            self.log(f"{r.link.name}: {t.id}. {t}")
            state, note = FAILED, ""
            try:
                note = self._perform(r, t)
                state = DONE
            except OutOfReach as e:                # another robot may be better placed
                note = str(e)
                t.cannot_reach.add(r.link.name)
                if any(not o.out_of_service and o.can_do(t, self.g.site) for o in self.robots):
                    state = PENDING
            except RobotStopped as e:              # needs a person. Nobody else is sent into the same spot.
                note = r.out_of_service = str(e)
            except RobotError as e:
                note = str(e)
                try:
                    if r.link.status().gripping:   # still holding something: do not start another job with full hands
                        r.out_of_service = f"still holding {t.item}"
                except RobotError as e2:
                    r.out_of_service = str(e2)
            except Exception as e:                 # a bug here must not leave the arm moving or the others waiting
                note = r.out_of_service = f"planner error: {e!r}"
                try:
                    r.link.estop()
                except RobotError:
                    pass
            with self._cv:
                t.state, t.note = state, note
                # A robot that stopped is still standing there, so the places it was using stay closed.
                if not r.out_of_service:
                    self._places -= {t.source, t.target}
                self._skip_dependants()
                self._close_blocked_places(r, t)
                self._cv.notify_all()
            if state == FAILED:
                self.log(f"{r.link.name}: {t.id}. FAILED: {note}")
            if r.out_of_service:
                self.log(f"{r.link.name}: out of service until a person resets it.")
                return

    def _close_blocked_places(self, r: Robot, failed: Task) -> None:
        if not r.out_of_service:
            return
        held = {failed.source, failed.target} - {""}
        for t in self.g.tasks.values():
            if t.state == PENDING and held & {t.source, t.target}:
                t.state, t.note = SKIPPED, f"{r.link.name} is stopped there"
        self._skip_dependants()

    def _perform(self, r: Robot, t: Task) -> str:
        site, link = self.g.site, r.link
        x, y, z = r.from_site(site.places[t.source].slots[t.source_slot])
        above = (x, y, z + site.hover_m)
        poses = [above]
        if t.action == "carry":
            tx, ty, tz = r.from_site(site.places[t.target].slots[t.target_slot])
            poses += [(x, y, z), (tx, ty, tz + site.hover_m), (tx, ty, tz)]
        if not all(link.can_reach(p, DOWN) for p in poses):
            raise OutOfReach(f"out of reach of {link.name}")
        if t.action == "look":
            link.move(t.id, above, DOWN)
            return "looked"
        item = site.items[t.item]
        for attempt in range(1, t.attempts + 1):
            link.open(t.id)
            link.move(t.id, above, DOWN)
            link.move(t.id, (x, y, z), DOWN, speed_m_s=0.10)
            if link.grip(t.id, item.grip_n):
                break
            link.open(t.id)
            link.move(t.id, above, DOWN, speed_m_s=0.10)
        else:
            raise RobotError(f"nothing to pick up at {t.source} #{t.source_slot + 1} after {t.attempts} tries")
        link.move(t.id, above, DOWN, speed_m_s=0.10, holding=True)
        link.move(t.id, (tx, ty, tz + site.hover_m), DOWN, speed_m_s=item.carry_m_s, holding=True)
        link.move(t.id, (tx, ty, tz), DOWN, speed_m_s=0.10, holding=True)
        link.open(t.id)
        link.move(t.id, (tx, ty, tz + site.hover_m), DOWN, speed_m_s=0.10)
        return f"picked up on try {attempt}"
