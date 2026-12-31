#!/usr/bin/env python3
"""GrabABot from the command line.

  python3 brain/orchestrator.py do "harvest 2 tomatoes from row 1 into the basket, then look at the plate"
  python3 brain/orchestrator.py do --plan-only "move all the parcels from the dock to the pallet"
  python3 brain/orchestrator.py run tasks.json
  python3 brain/orchestrator.py status | stop | reset | shutdown

Give --robot once per robot: HOST[:PORT][@X,Y,DEGREES], where X, Y and heading say where it stands on the site.
"""

import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(HERE))

from brain.dispatcher import Dispatcher, StopRequested
from brain.link import DEFAULT_PORT, RobotError, RobotLink, explain, read_key
from brain.tasks import DONE, PlanError, Robot, Scheduler, Site, TaskGraph


class CommandOp(IntEnum):
    NOOP = 0
    MOVE_TARGET = 1
    TRIGGER_ESTOP = 2
    RESET_ESTOP = 3
    REPLAY_ARCHIVE = 4
    SHUTDOWN = 255


def parse_robot(text: str, key: bytes) -> Robot:
    address, _, where = text.partition("@")
    host, _, port = address.partition(":")
    base = (0.0, 0.0, 0.0)
    if where:
        x, y, degrees = map(float, where.split(","))
        base = (x, y, math.radians(degrees))
        if not all(map(math.isfinite, base)):
            raise ValueError("position is not finite")
    return Robot(RobotLink(host, int(port or DEFAULT_PORT), key), base=base)


def stop_all(robots) -> int:
    """Tries every robot even if one fails."""
    bad = 0
    for r in robots:
        try:
            r.link.estop()
            print(f"{r.link.name}: stopped")
        except RobotError as e:
            bad = 1
            print(f"{r.link.name}: STOP NOT CONFIRMED. Cut its power. ({e})", file=sys.stderr)
    return bad


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("command", choices=["do", "run", "status", "stop", "reset", "shutdown"])
    p.add_argument("text", nargs="*", help="what to do, or the task file for 'run'")
    p.add_argument("--robot", action="append")
    p.add_argument("--key-file")
    p.add_argument("--site", default=os.path.join(HERE, "site.json"))
    p.add_argument("--plan-only", action="store_true", help="show the tasks and stop")
    a = p.parse_args(argv)
    try:
        key = read_key(a.key_file)
        robots = [parse_robot(r, key) for r in a.robot or ["127.0.0.1"]]
        if len({r.link.name for r in robots}) != len(robots):
            raise ValueError("the same robot is listed twice")
    except (OSError, ValueError) as e:
        print(f"Cannot start: {e}", file=sys.stderr)
        return 2

    if a.command == "stop":
        return stop_all(robots)
    if a.command in ("status", "reset", "shutdown"):
        bad = 0
        for r in robots:
            try:
                if a.command == "shutdown":
                    r.link.shutdown()
                    print(f"{r.link.name}: shut down")
                    continue
                t = r.link.reset() if a.command == "reset" else r.link.status()
                doing = "moving" if t.moving else "holding something" if t.gripping else "ready"
                stopped = explain(t.flags & ~0x30000)
                print(f"{r.link.name}: {doing if stopped == 'ok' else stopped}. Tool at ({', '.join(f'{v:.3f}' for v in t.tool_xyz)}) m, hottest motor {t.hottest_c:.0f} C")
            except RobotError as e:
                bad = 1
                print(f"{r.link.name}: {e}", file=sys.stderr)
        return bad

    try:
        site = Site.load(a.site)
        if a.command == "run":
            with open(a.text[0] if len(a.text) == 1 else "", encoding="utf-8") as f:
                graph = TaskGraph.from_json(site, f.read())
        else:
            graph = Dispatcher(site).plan(" ".join(a.text))
    except StopRequested:
        return stop_all(robots)
    except (OSError, ValueError) as e:
        print(e, file=sys.stderr)
        return 2
    for t in graph.tasks.values():
        print(f"{t.id}. {t}" + (f"  (after {', '.join(map(str, t.after))})" if t.after else ""))
    if a.plan_only:
        return 0
    print()
    ok = Scheduler(graph, robots).run()
    print()
    for t in graph.tasks.values():
        print(f"{t.id}. {t}: {t.state}" + (f" ({t.note})" if t.state != DONE and t.note else ""))
    return 0 if ok else 1


class FleetOrchestrator:
    def __init__(self, target_host: str = "127.0.0.1", target_port: int = DEFAULT_PORT, timeout_s: float = 0.5) -> None:
        self.addr = (target_host, target_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(timeout_s)
        self._seq = 0

    def send_command(
        self,
        op: CommandOp,
        task_id: int = 0,
        target_xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        force_limit_n: float = 0.0,
    ) -> TelemetryReport:
        self._seq += 1
        body = struct.pack(
            "<IHHII4d",
            WIRE_MAGIC,
            WIRE_VERSION,
            int(op),
            self._seq,
            task_id,
            target_xyz[0],
            target_xyz[1],
            target_xyz[2],
            force_limit_n,
        )
        crc = zlib.crc32(body) & 0xFFFFFFFF
        packet = body + struct.pack("<I", crc)
        self.sock.sendto(packet, self.addr)

        raw, _ = self.sock.recvfrom(RSP_SIZE)
        if len(raw) != RSP_SIZE:
            raise RuntimeError(f"Short telemetry frame: {len(raw)} bytes")

        unpacked = struct.unpack(RSP_FMT, raw)
        magic, ver, _, seq, task_id_rsp, status, *doubles_and_ts, rx_crc = unpacked
        calc_crc = zlib.crc32(raw[:-4]) & 0xFFFFFFFF
        if magic != WIRE_MAGIC or ver != WIRE_VERSION or rx_crc != calc_crc:
            raise RuntimeError("Telemetry frame failed magic/CRC verification")

        joints = tuple(doubles_and_ts[0:6])
        fk_xyz = (doubles_and_ts[6], doubles_and_ts[7], doubles_and_ts[8])
        ts_ns = doubles_and_ts[9]
        return TelemetryReport(seq, task_id_rsp, status, joints, fk_xyz, ts_ns)

    def dispatch(self, order: WorkOrder) -> TelemetryReport:
        return self.send_command(
            CommandOp.MOVE_TARGET,
            task_id=order.order_id,
            target_xyz=(order.target_xyz[0], order.target_xyz[1], order.target_xyz[2]),
            force_limit_n=order.force_limit_n,
        )

    def replay_routine(self, task_id: int) -> TelemetryReport:
        return self.send_command(CommandOp.REPLAY_ARCHIVE, task_id=task_id)

    def close(self) -> None:
        self.sock.close()


if __name__ == "__main__":
    sys.exit(main())
