#!/usr/bin/env python3
"""GrabABot Binary UDP Telemetry Bridge & Autonomous Labor Fleet Orchestrator."""

from dataclasses import dataclass
from enum import IntEnum
import socket
import struct
from typing import List, Tuple
import zlib

WIRE_MAGIC = 0x47424F54  # "GBOT"
WIRE_VERSION = 1
DEFAULT_PORT = 5570

CMD_FMT = "<IHHII4dI"
RSP_FMT = "<IHHIII9dQI"
CMD_SIZE = struct.calcsize(CMD_FMT)
RSP_SIZE = struct.calcsize(RSP_FMT)


class CommandOp(IntEnum):
    NOOP = 0
    MOVE_TARGET = 1
    TRIGGER_ESTOP = 2
    RESET_ESTOP = 3
    REPLAY_ARCHIVE = 4
    SHUTDOWN = 255


@dataclass
class WorkOrder:
    order_id: int
    sector: str
    action: str
    target_xyz: List[float]
    force_limit_n: float


@dataclass
class TelemetryReport:
    seq: int
    task_id: int
    status_flags: int
    joints_rad: Tuple[float, ...]
    fk_xyz: Tuple[float, float, float]
    kernel_timestamp_ns: int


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
    orchestrator = FleetOrchestrator()
    queue = [
        WorkOrder(1, "agriculture", "harvest_ripe_unit", [0.62, -0.24, 0.55], 6.0),
        WorkOrder(2, "culinary", "plate_precision_portion", [0.48, 0.18, 0.42], 3.5),
        WorkOrder(3, "logistics", "palletize_parcel", [0.85, 0.40, 0.70], 45.0),
    ]
    for item in queue:
        rpt = orchestrator.dispatch(item)
        fk_str = ", ".join(f"{v:.4f}" for v in rpt.fk_xyz)
        j_str = ", ".join(f"{v:.4f}" for v in rpt.joints_rad[:3])
        print(
            f"[TELEMETRY] seq={rpt.seq} task={rpt.task_id} ({item.sector}:{item.action}) "
            f"status=0x{rpt.status_flags:02x} joints=[{j_str}] fk=({fk_str})"
        )
    replay_rpt = orchestrator.replay_routine(1)
    rx, ry, rz = replay_rpt.fk_xyz
    print(f"[BDB REPLAY] task={replay_rpt.task_id} status=0x{replay_rpt.status_flags:02x} fk=({rx:.4f}, {ry:.4f}, {rz:.4f})")
    orchestrator.send_command(CommandOp.SHUTDOWN)
    orchestrator.close()
