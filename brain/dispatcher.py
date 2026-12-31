"""Plain English to a TaskGraph.

    "harvest 3 tomatoes from row 1 into the basket, then look at the plate"

This is a small fixed grammar, not a language model. It uses only the items and places in the site file, and
when any word does not fit it asks instead of guessing. To use an AI instead, have it write the JSON that
TaskGraph.from_json reads: it goes through the same checks.
"""

import re
from typing import Dict, List, Optional, Tuple

from .tasks import PlanError, Site, Task, TaskGraph

CARRY = set("bring carry fetch gather get grab harvest load move pack palletize pick place plate put serve sort stack take transfer unload".split())
LOOK = set("check examine inspect look view".split())
FROM, TO = {"from", "off"}, {"to", "into", "onto", "in", "on"}
FILLER = set("a all an at can could each every now of one out over please robot some that the there these this those up would you".split()) - {"all", "one", "a", "an", "some", "every", "each"}
NUMBER = {w: i for i, w in enumerate("zero one two three four five six seven eight nine ten eleven twelve".split())} | {"a": 1, "an": 1}
CONDITIONS = set("avoid but cannot don't dont except if instead never no not only skip unless until when while without".split())
STOP = re.compile(r"\b(stop|halt|freeze|abort|emergency|e-?stop)\b")


class StopRequested(Exception):
    """The text asked for a stop. It is never read as anything else."""


def _singular(w: str) -> List[str]:
    out = [w]
    if w.endswith("ies"): out.append(w[:-3] + "y")
    if w.endswith("es"): out.append(w[:-2])
    if w.endswith("s"): out.append(w[:-1])
    return out


class Dispatcher:
    def __init__(self, site: Site) -> None:
        self.site = site
        self.names: Dict[Tuple[str, ...], str] = {}
        for n in [*site.items, *site.places, *site.aliases]:
            self.names[tuple(n.lower().split())] = site.aliases.get(n, n)
        self.longest = max(map(len, self.names), default=0)

    def plan(self, text: str) -> TaskGraph:
        text = text.lower().replace("\u2019", "'")
        if STOP.search(text):
            raise StopRequested()
        tasks: List[Task] = []
        used: Dict[Tuple[str, str], int] = {}
        previous: List[int] = []
        for step in re.split(r"\s*(?:;|\.(?:\s|$)|,?\s*\b(?:and then|then|after that|afterwards)\b,?)\s*", text):
            if not step or not step.strip(" ,."):
                continue
            made: List[int] = []
            for clause in self._clauses(step):
                for t in self._clause(clause, used):
                    t.id, t.after = len(tasks) + 1, list(previous)
                    tasks.append(t)
                    made.append(t.id)
            previous = made or previous
        if not tasks:
            raise PlanError("What should I do? For example: " + self._example())
        return TaskGraph(self.site, tasks)

    def _example(self) -> str:
        places = list(self.site.places)
        if self.site.items and len(places) > 1:
            return f"'move 1 {next(iter(self.site.items))} from {places[0]} to {places[1]}'"
        return "'look at the table'"

    @staticmethod
    def _clauses(step: str) -> List[List[str]]:
        """Splits at 'and' or a comma, but only where a new verb follows."""
        words = re.findall(r"[a-z0-9'#-]+|,", step)
        out: List[List[str]] = [[]]
        skip: List[str] = []
        for i, w in enumerate(words):
            if skip and w == skip[0]:
                skip = skip[1:]
                continue
            if w in (",", "and"):
                rest = [x for x in words[i + 1:] if x not in (",", "and") and x not in FILLER]
                if len(rest) > 1 and rest[0] in CARRY and rest[1] in ("it", "them") and out[-1] and not TO & set(out[-1]):
                    skip = rest[:2]                 # "pick up X from A and put them in B" is one job
                elif rest and rest[0] in CARRY | LOOK and out[-1]:
                    out.append([])
                elif w == "and" and rest:
                    raise PlanError(f"I am not sure what 'and {rest[0]}' belongs to. Please say it as two jobs, for example 'move ... and move ...'.")
                continue
            out[-1].append(w)
        return [c for c in out if c]

    def _name_at(self, words: List[str], i: int) -> Optional[Tuple[str, int]]:
        for n in range(min(self.longest, len(words) - i), 0, -1):
            for last in _singular(words[i + n - 1]):
                hit = self.names.get((*words[i:i + n - 1], last))
                if hit:
                    return hit, n
        return None

    def _clause(self, words: List[str], used: Dict[Tuple[str, str], int]) -> List[Task]:
        said = " ".join(words)
        for w in words:
            if w in CONDITIONS or w.endswith("n't"):
                raise PlanError(f"I cannot follow conditions like '{w}' in \"{said}\". Please say only what to do.")
        verb = item = source = target = ""
        count: Optional[int] = None
        role, i = "", 0
        while i < len(words):
            w, hit = words[i], self._name_at(words, i)
            if not verb and w in CARRY | LOOK:                          # "plate a portion": a verb, though "plate" is also a place
                hit = None
            if hit:                                                     # known names win over grammar words
                name, n = hit
                i += n
                if name in self.site.items:
                    if item:
                        raise PlanError(f"Two items in \"{said}\": {item} and {name}. Please say them as two jobs.")
                    item = name
                elif role == "from" and not source:
                    source = name
                elif role == "to" and not target:
                    target = name
                elif verb in LOOK and not source:
                    source = name
                else:
                    raise PlanError(f"Is '{name}' where to take it from, or where to put it, in \"{said}\"?")
                role = ""
                continue
            i += 1
            if w in CARRY | LOOK and not verb: verb = w
            elif w in FROM: role = "from"
            elif w in TO: role = "to"
            elif w.isdigit() and count is None: count = int(w)
            elif w in NUMBER and count is None: count = NUMBER[w]
            elif w in ("all", "every", "each") and count is None: count = -1
            elif w in ("the", "this", "that") and count is None and not item: count = None
            elif w not in FILLER:
                raise PlanError(f"I do not know '{w}' in \"{said}\". Items: {', '.join(self.site.items)}. Places: {', '.join(self.site.places)}.")
        if role:
            raise PlanError(f"Which place, in \"{said}\"?")
        if not verb:
            raise PlanError(f"What should I do in \"{said}\"? For example: {self._example()}")
        if verb in LOOK:
            if not source or item or target or count is not None:
                raise PlanError(f"I can look at one place at a time. Places: {', '.join(self.site.places)}.")
            return [Task(0, "look", source)]
        for missing, what in ((item, "Which item"), (source, "From where"), (target, "To where")):
            if not missing:
                raise PlanError(f"{what}, in \"{said}\"?")
        if count is None:
            count = self._count_of_the(words, item, said)
        free_from = len(self.site.places[source].slots) - used.get(("from", source), 0)
        free_to = len(self.site.places[target].slots) - used.get(("to", target), 0)
        if count == -1:
            count = free_from
        if count < 1:
            raise PlanError(f"How many, in \"{said}\"?")
        if count > free_from:
            raise PlanError(f"{source} has only {free_from} position(s) left to take from.")
        if count > free_to:
            raise PlanError(f"{target} has room for only {free_to} more.")
        out = []
        for _ in range(count):
            a, b = used.get(("from", source), 0), used.get(("to", target), 0)
            used[("from", source)], used[("to", target)] = a + 1, b + 1
            out.append(Task(0, "carry", source, a, item, target, b))
        return out

    def _count_of_the(self, words: List[str], item: str, said: str) -> int:
        """'the tomato' is one. 'tomatoes' could be any number, so ask."""
        for i in range(len(words)):
            hit = self._name_at(words, i)
            if hit and hit[0] == item:
                if tuple(words[i:i + hit[1]]) in self.names:
                    return 1
                break
        raise PlanError(f"How many, in \"{said}\"? Say a number, or 'all'.")
