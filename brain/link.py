"""One robot, over the kernel's signed UDP link (wire version 2, include/grababot_bridge.hpp)."""

import hashlib
import hmac
import math
import socket
import struct
import threading
import time
from dataclasses import dataclass
from enum import IntEnum, IntFlag
from typing import Optional, Sequence, Tuple

WIRE_MAGIC = 0x47424F54  # "GBOT"
WIRE_VERSION = 2
DEFAULT_PORT = 5570
CMD = struct.Struct("<IHHQQII8d")
RSP = struct.Struct("<IHHQQQII17dQ")
TAG = 16


class CommandOp(IntEnum):
    STATUS = 0
    MOVE_TARGET = 1
    TRIGGER_ESTOP = 2
    RESET_ESTOP = 3
    GRIP = 4
    OPEN = 5
    STOP = 6
    SHUTDOWN = 255


class Flag(IntFlag):
    SAFETY_REJECTED = 1 << 0
    IK_UNREACHABLE = 1 << 1
    PATH_BLOCKED = 1 << 2
    BUSY = 1 << 3
    NOT_READY = 1 << 4
    STALE_SESSION = 1 << 5
    BAD_REQUEST = 1 << 6
    ESTOP_LATCHED = 1 << 8
    LINK_LOST = 1 << 9
    NODE_LOST = 1 << 10
    NODE_FAULT = 1 << 11
    CONTACT_STOP = 1 << 12
    FOLLOWING_ERROR = 1 << 13
    MOVING = 1 << 16
    GRIPPING = 1 << 17


REFUSED, STOPPED = 0x000000FF, 0x0000FF00
MEANING = {
    Flag.SAFETY_REJECTED: "refused: outside the reach, force or speed limits, or the robot is stopped",
    Flag.IK_UNREACHABLE: "the arm cannot reach that position",
    Flag.PATH_BLOCKED: "the way there is not clear",
    Flag.BUSY: "still moving",
    Flag.NOT_READY: "waiting for the motors",
    Flag.STALE_SESSION: "out-of-date command",
    Flag.BAD_REQUEST: "unknown command",
    Flag.ESTOP_LATCHED: "emergency stop",
    Flag.LINK_LOST: "lost contact with the planner during a move",
    Flag.NODE_LOST: "a motor stopped answering",
    Flag.NODE_FAULT: "a motor reported a fault",
    Flag.CONTACT_STOP: "touched something it should not have",
    Flag.FOLLOWING_ERROR: "the arm is not where it was told to be",
}


def explain(flags: int) -> str:
    return "; ".join(text for flag, text in MEANING.items() if flags & flag) or "ok"


class RobotError(Exception):
    """The robot could not do it. `flags` says why."""

    def __init__(self, message: str, flags: int = 0) -> None:
        super().__init__(message)
        self.flags = flags


class RobotStopped(RobotError):
    """A safety stop, or no answer at all. A person has to look before this robot does anything else."""


@dataclass
class Telemetry:
    task_id: int
    flags: int
    joints_rad: Tuple[float, ...]
    tool_xyz: Tuple[float, float, float]
    yaw_pitch_roll: Tuple[float, float, float]
    grip_force_n: float
    jaw_opening_m: float
    contact_n: float
    hottest_c: float
    progress: float
    kernel_timestamp_ns: int

    @property
    def moving(self) -> bool:
        return bool(self.flags & Flag.MOVING)

    @property
    def gripping(self) -> bool:
        return bool(self.flags & Flag.GRIPPING)


def read_key(path: Optional[str]) -> bytes:
    if not path:
        return b""
    with open(path, "rb") as f:
        key = f.read().rstrip(b" \t\r\n")
    if len(key) < 32:
        raise ValueError("Key is too short. Make one with: openssl rand -hex 32")
    return key


class RobotLink:
    def __init__(self, host: str = "127.0.0.1", port: int = DEFAULT_PORT, key: bytes = b"", timeout_s: float = 0.1, tries: int = 3) -> None:
        self.name = f"{host}:{port}"
        self._key, self._timeout, self._tries = key, timeout_s, tries
        self._session = self._seq = 0
        self._lock = threading.Lock()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.connect((host, port))          # also drops datagrams from any other address

    def close(self) -> None:
        self._sock.close()

    def _sign(self, body: bytes) -> bytes:
        return hmac.new(self._key, body, hashlib.sha256).digest()[:TAG]

    def _exchange(self, op: CommandOp, task_id: int, flags: int, values: Sequence[float]) -> Tuple[int, Telemetry]:
        self._seq = max(self._seq + 1, time.time_ns())
        body = CMD.pack(WIRE_MAGIC, WIRE_VERSION, op, self._session, self._seq, task_id & 0xFFFFFFFF, flags, *values)
        self._sock.send(body + self._sign(body))
        deadline = time.monotonic() + self._timeout
        while (left := deadline - time.monotonic()) > 0:
            self._sock.settimeout(left)
            raw = self._sock.recv(512)
            if len(raw) != RSP.size + TAG or not hmac.compare_digest(self._sign(raw[:-TAG]), raw[-TAG:]):
                continue
            magic, version, _, session, seq, last, task, status, *v, stamp = RSP.unpack(raw[:-TAG])
            if magic != WIRE_MAGIC or version != WIRE_VERSION or seq != self._seq:
                continue                          # an answer to an earlier, timed-out command
            if status & Flag.STALE_SESSION:
                self._session, self._seq = session, max(self._seq, last)
            return status, Telemetry(task, status, tuple(v[0:6]), tuple(v[6:9]), tuple(v[9:12]), *v[12:17], stamp)
        raise socket.timeout()

    def command(self, op: CommandOp, task_id: int = 0, xyz: Sequence[float] = (0, 0, 0), ypr: Optional[Sequence[float]] = None,
                force_n: float = 0.0, speed_m_s: float = 0.0, check_only: bool = False) -> Telemetry:
        """Sends one command and returns the answer. Raises RobotStopped if the kernel stays silent."""
        values = [*xyz, *(ypr or (0.0, 0.0, 0.0)), force_n, speed_m_s]
        with self._lock:
            for _ in range(self._tries + 1):
                try:
                    status, t = self._exchange(op, task_id, (1 if ypr else 0) | (2 if check_only else 0), values)
                except (socket.timeout, ConnectionRefusedError):
                    # Sending a move, grip or stop twice does no harm: the second copy is refused or changes nothing.
                    time.sleep(0.01)
                    continue
                if not status & Flag.STALE_SESSION or op == CommandOp.TRIGGER_ESTOP:
                    return t
        raise RobotStopped("No answer. The kernel is not running, or the key is wrong.")

    # ---- what a planner uses. Each waits until it is done, and raises if it was not.
    def status(self) -> Telemetry:
        return self.command(CommandOp.STATUS)

    def _checked(self, t: Telemetry, what: str) -> Telemetry:
        if t.flags & STOPPED:
            raise RobotStopped(f"{what}: {explain(t.flags & STOPPED)}", t.flags)
        if t.flags & REFUSED:
            raise RobotError(f"{what}: {explain(t.flags & REFUSED)}", t.flags)
        return t

    def wait_ready(self, timeout_s: float = 3.0) -> Telemetry:
        end = time.monotonic() + timeout_s
        while (t := self.status()).flags & Flag.NOT_READY and time.monotonic() < end:
            time.sleep(0.02)
        return self._checked(t, "starting")

    def move(self, task_id: int, xyz: Sequence[float], ypr: Optional[Sequence[float]] = None, contact_n: float = 30.0,
             speed_m_s: float = 0.25, holding: bool = False, tolerance_m: float = 0.01) -> Telemetry:
        """`holding`: fail if the object is dropped on the way."""
        t = self.command(CommandOp.MOVE_TARGET, task_id, xyz, ypr, contact_n, speed_m_s)
        if t.flags & Flag.BUSY and t.task_id == task_id:       # our own first copy arrived, its answer did not
            t.flags &= ~Flag.BUSY
        self._checked(t, "move")
        still_since, dropped = None, False
        while True:
            t = self._checked(self.status(), "move")
            dropped = dropped or (holding and not t.gripping)
            if not t.moving:
                if math.dist(t.tool_xyz, xyz) <= tolerance_m:
                    break
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since > 1.5:
                    raise RobotError(f"stopped {math.dist(t.tool_xyz, xyz) * 1000:.0f} mm short of the target", t.flags)
            time.sleep(0.02)
        if dropped:
            raise RobotStopped("dropped what it was carrying", t.flags)
        return t

    def can_reach(self, xyz: Sequence[float], ypr: Optional[Sequence[float]] = None) -> bool:
        t = self.command(CommandOp.MOVE_TARGET, 0, xyz, ypr, 30.0, 0.25, check_only=True)
        if t.flags & STOPPED:
            raise RobotStopped(explain(t.flags & STOPPED), t.flags)
        return not t.flags & REFUSED

    def grip(self, task_id: int, force_n: float, timeout_s: float = 8.0) -> bool:
        """True if something is held. False if the jaws closed on nothing."""
        self._checked(self.command(CommandOp.GRIP, task_id, force_n=force_n), "grip")
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            t = self._checked(self.status(), "grip")
            if t.gripping:
                return True
            if t.jaw_opening_m < 0.002:
                return False
            time.sleep(0.02)
        return False

    def open(self, task_id: int, timeout_s: float = 3.0) -> None:
        self._checked(self.command(CommandOp.OPEN, task_id), "open")
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            if self._checked(self.status(), "open").jaw_opening_m > 0.09:
                return
            time.sleep(0.02)
        raise RobotError("the gripper did not open")

    def stop(self) -> Telemetry:
        return self.command(CommandOp.STOP)

    def estop(self) -> Telemetry:
        return self.command(CommandOp.TRIGGER_ESTOP)

    def reset(self, timeout_s: float = 2.0) -> Telemetry:
        """Only ever called because a person asked."""
        self.command(CommandOp.RESET_ESTOP)
        return self.wait_ready(timeout_s)

    def shutdown(self) -> None:
        self.command(CommandOp.SHUTDOWN)
