import random

from amr_bench.busload import frame_bits_best, frame_bits_worst
from amr_bench.can_log import (
    can_crc15,
    crc8_sae_j1850,
    e2e_crc,
    e2e_ok,
    frame_bits,
    parse_lines,
)


def test_parse_candump_lines():
    lines = [
        "(1734480000.123456) vcan0 100#0011223344",
        "(1734480000.200000) vcan1 18FF0001#AA",
        "(1734480000.300000) vcan0 123#R",
        "(1734480000.400000) vcan0 123##1AABB",
        "garbage",
        "(1734480000.500000) vcan0 701#",
    ]
    frames = list(parse_lines(lines))
    assert [(f.iface, f.can_id, f.data, f.extended) for f in frames] == [
        ("vcan0", 0x100, bytes.fromhex("0011223344"), False),
        ("vcan1", 0x18FF0001, b"\xaa", True),
        ("vcan0", 0x701, b"", False),
    ]
    assert frames[0].t == 1734480000.123456


def test_crc_check_values():
    assert crc8_sae_j1850(b"123456789") == 0x4B
    bits = [(byte >> b) & 1 for byte in b"123456789" for b in range(7, -1, -1)]
    assert can_crc15(bits) == 0x059E


def test_e2e():
    payload = bytearray([0, 0x31, 0x10, 0x00, 0xF0, 0xFF])
    payload[0] = e2e_crc(0x100, bytes(payload))
    from amr_bench.can_log import Frame

    assert e2e_ok(Frame(0.0, "vcan0", 0x100, bytes(payload)))
    payload[3] ^= 1
    assert not e2e_ok(Frame(0.0, "vcan0", 0x100, bytes(payload)))


def test_frame_bits_matches_cpp_vector_and_bounds():
    assert frame_bits(0, b"") == 53  # as amr_fault_injector's CanTiming test
    rng = random.Random(7)
    for _ in range(2000):
        n = rng.randint(0, 8)
        data = bytes(rng.randrange(256) for _ in range(n))
        bits = frame_bits(rng.randrange(0x800), data)
        assert frame_bits_best(n) <= bits <= frame_bits_worst(n)
