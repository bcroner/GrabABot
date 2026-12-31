"""Language, task graph, and the real kernel driven over UDP, including attacks and failures.

python3 tests/test_brain.py [grababot_daemon] [grababot_nodes]
"""
import json, math, os, random, signal, socket, subprocess, sys, tempfile, threading, time, unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from brain import link as L
from brain.dispatcher import Dispatcher, StopRequested
from brain.link import CommandOp, Flag, RobotError, RobotLink, RobotStopped
from brain.orchestrator import main
from brain.tasks import DONE, DOWN, FAILED, SKIPPED, PlanError, Robot, Scheduler, Site, Task, TaskGraph

BIN = [os.path.abspath(p) for p in sys.argv[1:3]] or [os.path.join(ROOT, "build", n) for n in ("grababot_daemon", "grababot_nodes")]
SITE = Site.load(os.path.join(ROOT, "brain", "site.json"))
quiet = lambda *_: None


def free_ports(n=1):
    while True:
        base, socks = random.randint(20000, 60000), []
        try:
            for i in range(n):
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); socks.append(s); s.bind(("127.0.0.1", base + i))
            return base
        except OSError:
            pass
        finally:
            for s in socks: s.close()


class Kernel:
    def __init__(self, *args, key=b""):
        self.port, self.key = free_ports(), key
        self.p = subprocess.Popen([BIN[0], str(self.port), *args], stdout=subprocess.DEVNULL)
        self.link = self.connect(); end = time.time() + 5
        while True:
            try: self.link.wait_ready(); break
            except RobotError:
                if time.time() > end: raise
    def connect(self, **k): return RobotLink("127.0.0.1", self.port, k.pop("key", self.key), **k)
    def __enter__(self): return self
    def __exit__(self, *_): self.p.kill(); self.p.wait(); self.link.close()


class Language(unittest.TestCase):
    def plan(self, s): return [(str(t), t.after) for t in Dispatcher(SITE).plan(s).tasks.values()]
    def test_understands(self):
        self.assertEqual(self.plan("Please harvest two tomatoes from row 1 into the basket, then look at the plate."),
            [("carry tomato from row 1 #1 to basket #1", []), ("carry tomato from row 1 #2 to basket #2", []), ("look at plate", [1, 2])])
        self.assertEqual(self.plan("plate a portion from the counter on the plate"), [("carry portion from counter #1 to plate #1", [])])
        self.assertEqual(self.plan("pick up the box from the loading dock and put it on the pallet"), [("carry parcel from dock #1 to pallet #1", [])])
        self.assertEqual(self.plan("pick all tomatoes from row 2 and put them in the basket and check the dock")[-1], ("look at dock", []))
        self.assertEqual(self.plan("move 1 tomato from row 1 to the basket and move 1 tomato from row 2 to the basket")[1], ("carry tomato from row 2 #1 to basket #2", []))
        self.assertEqual(len(self.plan("stack all the parcels from the dock on the pallet")), 3)
    def test_asks_instead_of_guessing(self):
        for s in ("", "hello", "move tomatoes from row 1 to the basket", "gently move a tomato from row 1 to the basket", "don't move the parcel from the dock to the pallet",
                  "move the parcel from the dock to the pallet unless it is heavy", "move a knife from the counter to the plate", "move a tomato to the basket", "move a tomato from row 1",
                  "move 9 tomatoes from row 1 to the basket", "move 0 tomatoes from row 1 to the basket", "move a tomato from the basket to the basket", "look at the kitchen", "look at",
                  "move a tomato and a portion from row 1 to the basket", "move 2 3 tomatoes from row 1 to the basket", "move a tomato from row 1 to", "pick a tomato row 1 basket"):
            with self.assertRaises(PlanError, msg=s): self.plan(s)
    def test_stop_always_wins(self):
        for s in ("stop", "please STOP now", "move the box from the dock to the pallet, no, halt!", "e-stop", "emergency"):
            with self.assertRaises(StopRequested, msg=s): self.plan(s)
    def test_random_words_never_crash(self):
        r = random.Random(3); w = "move plate look the a 2 all tomato tomatoes row 1 basket from to in and then , . them it box dock loading".split()
        n = 0
        for _ in range(20000):
            try: n += len(self.plan(" ".join(r.choices(w, k=r.randint(1, 12))))) > 0
            except PlanError: pass
        self.assertGreater(n, 5)


class Graph(unittest.TestCase):
    good = dict(id=1, action="carry", item="tomato", source="row 1", target="basket")
    def bad(self, *rows):
        with self.assertRaises(PlanError): TaskGraph.from_json(SITE, json.dumps({"tasks": rows}))
    def test_checks(self):
        g = self.good; TaskGraph.from_json(SITE, json.dumps({"tasks": [g]}))
        for change in (dict(action="throw"), dict(item="knife"), dict(source="moon"), dict(source=[1]), dict(source_slot=4), dict(source_slot=-1), dict(source_slot=True), dict(target="row 1"), dict(id=0), dict(id="1"), dict(attempts=99), dict(after=[2]), dict(after=[1]), dict(after=3), dict(state="done"), dict(priority="x")):
            with self.subTest(change): self.bad({**g, **change})
        self.bad(g, g); self.bad(g, {**g, "id": 2, "source_slot": 1})
        self.bad({**g, "after": [2]}, {**g, "id": 2, "target_slot": 1, "after": [1]})
        for text in ("", "[]", "{}", '{"tasks": 3}', '{"tasks": [3]}', '{"tasks": [{}]}'):
            with self.assertRaises(PlanError): TaskGraph.from_json(SITE, text)
    def test_site_file(self):
        for d in ({}, {"items": {"a": {"grip_n": -1}}, "places": {}}, {"items": {"a": {"grip_n": float("nan")}}, "places": {}}, {"items": {}, "places": {"p": {"xyz": [1, 2]}}}, {"items": {}, "places": {}, "aliases": {"x": "y"}}):
            with self.assertRaises(PlanError): Site(d)


class OverUdp(unittest.TestCase):
    def carry(self, i=1, **k): return Task(i, "carry", "row 1", 0, "tomato", "basket", 0, **k)
    def background(self, s):
        out = []; t = threading.Thread(target=lambda: out.append(s.run())); t.start(); return t, out
    def test_example_site_is_reachable(self):
        with Kernel() as k:
            for n, p in SITE.places.items():
                for x, y, z in p.slots:
                    self.assertTrue(k.link.can_reach((x, y, z), DOWN) and k.link.can_reach((x, y, z + SITE.hover_m), DOWN), n)
            self.assertFalse(k.link.can_reach((1.7, 0, .4), DOWN))
    def test_carry_and_look(self):
        with Kernel() as k:
            g = Dispatcher(SITE).plan("move the parcel from the dock to the pallet, then look at the plate")
            self.assertTrue(Scheduler(g, [Robot(k.link)], quiet).run()); x, y, z = SITE.places["plate"].slots[0]
            self.assertLess(math.dist(k.link.status().tool_xyz, (x, y, z + SITE.hover_m)), .01)
    def test_nothing_there(self):
        with Kernel("--sim-object", "0") as k:
            g = TaskGraph(SITE, [self.carry(), Task(2, "look", "plate", after=[1]), Task(3, "look", "dock")]); r = Robot(k.link)
            self.assertFalse(Scheduler(g, [r], quiet).run())
            self.assertEqual([t.state for t in g.tasks.values()], [FAILED, SKIPPED, DONE]); self.assertIn("nothing to pick up", g.tasks[1].note); self.assertEqual(r.out_of_service, "")
    def test_two_robots_share_the_work(self):
        with Kernel() as a, Kernel() as b:
            g = Dispatcher(SITE).plan("look at row 1 and look at row 2 and look at the dock and look at the plate"); self.assertTrue(Scheduler(g, [Robot(a.link), Robot(b.link)], quiet).run())
            self.assertEqual(len({t.robot for t in g.tasks.values()}), 2)
    def test_a_better_placed_robot_takes_over(self):
        with Kernel() as a, Kernel() as b:
            g = TaskGraph(SITE, [Task(1, "look", "pallet")]); far, near = Robot(a.link, base=(5., 5., 0.)), Robot(b.link, base=(1.0, -.7, math.pi))
            self.assertTrue(Scheduler(g, [far, near], quiet).run()); self.assertEqual(g.tasks[1].robot, b.link.name)
            self.assertLess(math.dist(b.link.status().tool_xyz, (.6, 0, .15 + SITE.hover_m)), .01)
    def test_stopped_robot_blocks_its_places_and_the_other_carries_on(self):
        with Kernel() as a, Kernel() as b:
            g = TaskGraph(SITE, [self.carry(cannot_reach={b.link.name}), Task(2, "look", "dock"), Task(3, "carry", "row 2", 0, "tomato", "basket", 1)]); ra, rb = Robot(a.link, {"agriculture"}), Robot(b.link)
            t, out = self.background(Scheduler(g, [ra, rb], quiet)); time.sleep(1.0); c = a.connect(); c.estop(); c.close(); t.join(60)
            self.assertEqual(out, [False]); self.assertEqual([x.state for x in g.tasks.values()], [FAILED, DONE, SKIPPED]); self.assertIn("emergency stop", ra.out_of_service)
    def test_halt_stops_everything(self):
        with Kernel() as a, Kernel() as b:
            s = Scheduler(Dispatcher(SITE).plan("look at row 1 and look at the dock"), [Robot(a.link), Robot(b.link)], quiet); t, out = self.background(s); time.sleep(.5); s.halt(); t.join(10)
            self.assertEqual(out, [False]); self.assertTrue(all(k.link.status().flags & Flag.ESTOP_LATCHED for k in (a, b)))
    def test_planner_dies_mid_move(self):
        with Kernel() as k:
            k.link.command(CommandOp.MOVE_TARGET, 1, (.5, -.6, .3), DOWN, 30, .2); time.sleep(1.5); t = k.link.status()
            self.assertTrue(t.flags & Flag.LINK_LOST and not t.moving); q = t.tool_xyz; time.sleep(.3); self.assertLess(math.dist(q, k.link.status().tool_xyz), .002)
            with self.assertRaises(RobotStopped): k.link.move(2, (.5, 0, .5))
            k.link.reset(); k.link.move(3, (.5, 0, .5))
    def test_nonsense_numbers(self):
        with Kernel() as k:
            for v in (math.nan, math.inf, -math.inf, 1e300):
                for i in range(8):
                    a = [.5, 0, .5, 0, 0, 0, 30, .2]; a[i] = v; t = k.link.command(CommandOp.MOVE_TARGET, 1, a[:3], a[3:6], a[6], a[7])
                    if not (i in (3, 5) or i == 4 or i == 7) or v != 1e300: self.assertTrue(t.flags & L.REFUSED, (v, i))
                    k.link.stop()
                    while k.link.status().moving: time.sleep(.01)
    def test_strangers_are_ignored(self):
        with tempfile.NamedTemporaryFile("w", suffix=".key") as f:
            f.write("s" * 40 + "\n"); f.flush()
            with Kernel("--key-file", f.name, key=b"s" * 40) as k:
                for bad in (b"", b"x" * 40):
                    c = k.connect(key=bad, tries=1)
                    for op in (CommandOp.TRIGGER_ESTOP, CommandOp.SHUTDOWN, CommandOp.STATUS):
                        with self.assertRaises(RobotStopped): c.command(op)
                    c.close()
                self.assertEqual(k.link.status().flags, 0)
                # A recorded reset must not undo a later emergency stop, nor a recorded move start one.
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(1); k.link.reset()
                for op in (CommandOp.RESET_ESTOP, CommandOp.MOVE_TARGET):
                    t = k.link; t._seq = max(t._seq + 1, time.time_ns()); body = L.CMD.pack(L.WIRE_MAGIC, 2, op, t._session, t._seq, 1, 0, .5, .3, .5, 0, 0, 0, 30, .2); rec = body + t._sign(body)
                    s.sendto(rec, ("127.0.0.1", k.port)); s.recv(512); time.sleep(.3); k.link.estop(); s.sendto(rec, ("127.0.0.1", k.port)); s.recv(512); time.sleep(.2)
                    self.assertTrue(k.link.status().flags & Flag.ESTOP_LATCHED); k.link.reset()
                # Damaged, oversized and random datagrams
                r = random.Random(1)
                for _ in range(3000): s.sendto(r.randbytes(r.choice([0, 1, 111, 112, 113, 600])), ("127.0.0.1", k.port))
                for i in range(len(rec)): s.sendto(rec[:i] + bytes([rec[i] ^ 1]) + rec[i + 1:], ("127.0.0.1", k.port))
                s.close(); self.assertEqual(k.link.status().flags, 0); k.link.move(9, (.5, .1, .5))
    def test_refuses_an_open_network(self):
        for args in (["--bind", "0.0.0.0"], ["--nodes", "10.0.0.5"]): self.assertEqual(subprocess.run([BIN[0], str(free_ports()), *args], capture_output=True, timeout=5).returncode, 1)
        self.assertEqual(subprocess.run([BIN[1], "--bind", "0.0.0.0"], capture_output=True, timeout=5).returncode, 1)
    def test_port_cannot_be_shared(self):
        with Kernel() as k: self.assertEqual(subprocess.run([BIN[0], str(k.port)], capture_output=True, timeout=5).returncode, 1)
    def test_separate_motor_nodes(self):
        with tempfile.NamedTemporaryFile("w", suffix=".key") as f:
            f.write("n" * 40); f.flush(); port = free_ports(7); start = lambda: subprocess.Popen([BIN[1], "--port", str(port), "--key-file", f.name], stdout=subprocess.DEVNULL); n = start()
            try:
                with Kernel("--nodes", f"127.0.0.1:{port}", "--key-file", f.name, key=b"n" * 40) as k:
                    g = TaskGraph(SITE, [self.carry()]); self.assertTrue(Scheduler(g, [Robot(k.link)], quiet).run(), g.tasks[1].note)
                    k.link.command(CommandOp.MOVE_TARGET, 2, (.5, -.6, .3), DOWN, 30, .2); time.sleep(.3); n.kill(); n.wait(); time.sleep(.5)
                    self.assertTrue(k.link.status().flags & Flag.NODE_LOST); n = start(); time.sleep(.5)
                    self.assertTrue(k.link.status().flags & Flag.NODE_LOST)                      # does not restart by itself
                    k.link.reset(); k.link.move(3, (.5, .1, .5))
            finally: n.kill(); n.wait()
    def test_signal_and_command_line(self):
        with Kernel() as k:
            r = ["--robot", f"127.0.0.1:{k.port}"]; out, sys.stdout = sys.stdout, open(os.devnull, "w"); err, sys.stderr = sys.stderr, sys.stdout
            try:
                self.assertEqual(main(["do", *r, "look at the plate"]), 0); self.assertEqual(main(["do", *r, "dance"]), 2); self.assertEqual(main(["do", *r, "stop!"]), 0)
                self.assertEqual(main(["do", *r, "look at the plate"]), 1); self.assertEqual(main(["reset", *r]), 0); self.assertEqual(main(["status", *r]), 0); self.assertEqual(main(["do", "--robot", "127.0.0.1:x", "look at the plate"]), 2)
                k.p.send_signal(signal.SIGTERM); self.assertEqual(k.p.wait(3), 0); self.assertEqual(main(["stop", *r]), 1)      # says so when a stop is not confirmed
            finally: sys.stdout.close(); sys.stdout, sys.stderr = out, err


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1])
