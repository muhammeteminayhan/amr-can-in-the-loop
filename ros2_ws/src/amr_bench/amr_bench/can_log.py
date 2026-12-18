"""candump -L logs, the E2E CRC of the AMR protocol and exact CAN frame lengths.

Exact frame length: the bit-stuffed length of a CAN 2.0A data frame, the same
computation as amr_fault_injector::frame_bits (SOF..CRC stuffed, then CRC delimiter,
ACK, EOF and the 3-bit intermission).
"""

from __future__ import annotations

import re
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from pathlib import Path

_LINE = re.compile(
    r"^\((?P<t>\d+\.\d+)\)\s+(?P<iface>\S+)\s+(?P<id>[0-9A-Fa-f]{3}|[0-9A-Fa-f]{8})"
    r"#(?P<rest>\S*)"
)


@dataclass(frozen=True)
class Frame:
    t: float  # s, from the capture socket's kernel timestamp
    iface: str
    can_id: int
    data: bytes
    extended: bool = False


def parse_lines(lines: Iterable[str]) -> Iterator[Frame]:
    """Classic CAN data frames from candump -L lines; remote, FD and other lines are skipped."""
    for line in lines:
        m = _LINE.match(line.strip())
        if not m:
            continue
        rest = m["rest"]
        if rest.startswith(("#", "R")):  # CAN FD (##) or remote frame
            continue
        if len(rest) % 2 or len(rest) > 16:
            continue
        yield Frame(
            t=float(m["t"]),
            iface=m["iface"],
            can_id=int(m["id"], 16),
            data=bytes.fromhex(rest),
            extended=len(m["id"]) == 8,
        )


def read_log(path: Path) -> list[Frame]:
    with path.open(encoding="ascii") as f:
        return list(parse_lines(f))


def crc8_sae_j1850(data: bytes) -> int:
    crc = 0xFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


def e2e_crc(can_id: int, data: bytes) -> int:
    """CRC-8 over the data ID (the CAN ID, little-endian) and the payload after byte 0."""
    return crc8_sae_j1850(bytes([can_id & 0xFF, (can_id >> 8) & 0xFF]) + data[1:])


def e2e_ok(frame: Frame) -> bool:
    return len(frame.data) >= 2 and frame.data[0] == e2e_crc(frame.can_id, frame.data)


def e2e_counter(frame: Frame) -> int:
    return frame.data[1] & 0x0F


def can_crc15(bits: list[int]) -> int:
    crc = 0
    for bit in bits:
        nxt = ((crc >> 14) & 1) != bit
        crc = (crc << 1) & 0x7FFF
        if nxt:
            crc ^= 0x4599
    return crc


def frame_bits(can_id: int, data: bytes) -> int:
    """Exact length on the wire (bits) of a CAN 2.0A data frame, interframe space included."""
    if len(data) > 8:
        raise ValueError("classic CAN carries at most 8 bytes")
    bits: list[int] = []

    def put(value: int, width: int) -> None:
        bits.extend((value >> b) & 1 for b in range(width - 1, -1, -1))

    put(0, 1)  # SOF
    put(can_id & 0x7FF, 11)
    put(0, 3)  # RTR, IDE, r0
    put(len(data), 4)
    for byte in data:
        put(byte, 8)
    put(can_crc15(bits), 15)

    stuff = 0
    run = 1
    level = bits[0]
    for bit in bits[1:]:
        if bit == level:
            run += 1
            if run == 5:
                stuff += 1
                level ^= 1  # the stuff bit starts the next run
                run = 1
        else:
            level = bit
            run = 1
    return len(bits) + stuff + 13
