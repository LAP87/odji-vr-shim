# SPDX-License-Identifier: MIT
"""Clean-room codec for the G2 Virtual Flight PC video wire protocol.

This module implements only the published/documented wire format and has no
USB or hardware dependency:

  * DUML v1 framing with DJI CRC8 (seed 0x77, reflected poly 0x8c) and CRC16
    (seed 0x3692, reflected poly 0x8408)
  * PC handshake: heartbeat 00/00 -> 28/0, identity 00/ff -> 28/1, simulator
    mode 0b/1a -> 28/0
  * video command 0b/53 -> 28/1 with the 32-byte fragment header, 978 encoded
    bytes per V1 packet, and the tested 56,000-byte per-frame cap

See ``self_test`` and tests/test_g2_vf.py. The USB transport/sender is not
implemented here yet. Source facts: goggles-bridge docs/PROTOCOL.md, jakub-nev work/PROTOCOL.md,
and xzandor/G2SimLink G2DumlProtocol.swift (protocol facts only; no code copied).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Iterator

PC_ADDR = 0x2A          # type 10, id 1
GOGGLES_CTRL = 0x1C    # type 28, id 0
GOGGLES_VID = 0x3C     # type 28, id 1

HEARTBEAT = (0x00, 0x00)
IDENTITY = (0x00, 0xFF)
SIM_MODE = (0x0B, 0x1A)
VIDEO = (0x0B, 0x53)

HEARTBEAT_PAYLOAD = bytes.fromhex("000020000000")
SIM_MODE_PAYLOAD = bytes.fromhex("01010000")
VIDEO_HEADER_LEN = 32
V1_OVERHEAD = 13
V1_MAX = 1023
VIDEO_CHUNK = V1_MAX - V1_OVERHEAD - VIDEO_HEADER_LEN  # 978
MAX_FRAME_BYTES = 56_000

# Host USB descriptor expectations (G2 stock PC mode).
VID_STOCK = 0x2CA3
PID_STOCK = 0x0020
PID_DIAGNOSTIC = 0x0021
VIDEO_INTERFACE = 4
VIDEO_CLASS = (0xFF, 0x43, 0x01)
VIDEO_EP_OUT = 0x04
VIDEO_EP_IN = 0x85


def crc8(data: bytes) -> int:
    c = 0x77
    for byte in data:
        c ^= byte
        for _ in range(8):
            c = ((c >> 1) ^ 0x8C) if (c & 1) else (c >> 1)
    return c & 0xFF


def crc16(data: bytes) -> int:
    c = 0x3692
    for byte in data:
        c ^= byte
        for _ in range(8):
            c = ((c >> 1) ^ 0x8408) if (c & 1) else (c >> 1)
    return c & 0xFFFF


@dataclass(frozen=True)
class DumlFrame:
    sender: int
    receiver: int
    seq: int
    response: bool
    ack: int
    cmd_set: int
    cmd_id: int
    payload: bytes

    @property
    def cmd(self) -> tuple[int, int]:
        return (self.cmd_set, self.cmd_id)


def pack_addr(kind: int, index: int) -> int:
    return (kind & 0x1F) | ((index & 0x07) << 5)


def unpack_addr(value: int) -> tuple[int, int]:
    return (value & 0x1F, (value >> 5) & 0x07)


def encode_v1(
    sender: int,
    receiver: int,
    seq: int,
    cmd: tuple[int, int],
    payload: bytes = b"",
    *,
    ack: int = 2,
    response: bool = False,
) -> bytes:
    total = V1_OVERHEAD + len(payload)
    if total > V1_MAX:
        raise ValueError("DUML v1 frame exceeds 1023 bytes")
    head = bytes((0x55, total & 0xFF, ((total >> 8) & 0x03) | 0x04))
    body = bytearray(head)
    body += bytes((crc8(head), sender & 0xFF, receiver & 0xFF))
    body += seq.to_bytes(2, "little")
    body.append(((1 if response else 0) << 7) | ((ack & 0x03) << 5))
    body += bytes((cmd[0] & 0xFF, cmd[1] & 0xFF))
    body += payload
    return bytes(body) + crc16(bytes(body)).to_bytes(2, "little")


def parse_v1(data: bytes) -> DumlFrame | None:
    if len(data) < V1_OVERHEAD or data[0] != 0x55:
        return None
    size_ver = data[1] | (data[2] << 8)
    total = size_ver & 0x03FF
    if (size_ver >> 10) != 1 or total < V1_OVERHEAD or total != len(data):
        return None
    if crc8(data[:3]) != data[3]:
        return None
    if crc16(data[:-2]) != int.from_bytes(data[-2:], "little"):
        return None
    if data[8] & 0x1F:
        return None
    return DumlFrame(
        sender=data[4],
        receiver=data[5],
        seq=int.from_bytes(data[6:8], "little"),
        response=bool(data[8] & 0x80),
        ack=(data[8] >> 5) & 0x03,
        cmd_set=data[9],
        cmd_id=data[10],
        payload=bytes(data[11:-2]),
    )


def iter_v1(buf: bytearray) -> Iterator[DumlFrame]:
    """Consume complete, CRC-valid V1 frames from the front of *buf*."""
    while len(buf) >= 4:
        if buf[0] != 0x55 or (buf[2] >> 2) != 1:
            del buf[0]
            continue
        total = (buf[1] | (buf[2] << 8)) & 0x03FF
        if total < V1_OVERHEAD:
            del buf[0]
            continue
        if len(buf) < total:
            return
        raw = bytes(buf[:total])
        frame = parse_v1(raw)
        if frame is None:
            del buf[0]
            continue
        del buf[:total]
        yield frame


def video_header(
    fragment_no: int,
    split: bool,
    last: bool,
    first: bool,
    timestamp_ms: int,
    encoded_len: int,
) -> bytes:
    # The goggles keep the low 32 bits of Unix milliseconds and sign-extend them to i64.
    t = ((timestamp_ms + 2**31) % 2**32) - 2**31
    return (
        bytes((0, int(split), int(last), 0))
        + (fragment_no & 0xFFFFFFFF).to_bytes(4, "little")
        + t.to_bytes(8, "little", signed=True)
        + VIDEO_HEADER_LEN.to_bytes(4, "little")
        + encoded_len.to_bytes(4, "little")
        + bytes((int(first), 0, 0, 0, 0, 0, 0, 0))
    )


@dataclass
class VideoPacketizer:
    """Stateful 0b/53 fragmenter sharing the control sequence counter."""

    seq: int = 0
    fragment_no: int = 0

    def fragment(
        self, access_unit: bytes, timestamp_ms: int
    ) -> list[bytes]:
        if not access_unit:
            raise ValueError("empty access unit")
        if len(access_unit) > MAX_FRAME_BYTES:
            raise ValueError(
                f"{len(access_unit)}-byte frame exceeds the tested {MAX_FRAME_BYTES}-byte safety cap"
            )
        chunks = [access_unit[i : i + VIDEO_CHUNK] for i in range(0, len(access_unit), VIDEO_CHUNK)]
        out: list[bytes] = []
        for n, chunk in enumerate(chunks):
            header = video_header(
                self.fragment_no,
                len(chunks) > 1,
                n == len(chunks) - 1,
                n == 0,
                timestamp_ms,
                len(chunk),
            )
            out.append(
                encode_v1(
                    PC_ADDR,
                    GOGGLES_VID,
                    self.seq,
                    VIDEO,
                    header + chunk,
                    ack=0,
                )
            )
            self.seq = (self.seq + 1) & 0xFFFF
            self.fragment_no = (self.fragment_no + 1) & 0xFFFFFFFF
        return out


class Handshake:
    """Timing-agnostic PC-side Virtual Flight handshake state machine.

    Feed received frames to :meth:`on_frame` and call :meth:`poll` at most every
    50 ms; it returns the V1 packets that should be written to MI04.
    """

    HEARTBEAT_PERIOD = 0.5
    SIM_RETRY_PERIOD = 1.0
    LOST_AFTER = 2.0

    def __init__(self, now: float = 0.0) -> None:
        self.now = now
        self.seq = 0
        self.ready = False
        self.identity: str | None = None
        self.refused: str | None = None
        self.last_reply: float | None = None
        self._last_heartbeat: float | None = None
        self._last_sim: float | None = None
        self._pending: dict[int, tuple[int, tuple[int, int], float]] = {}

    def _next_seq(self) -> int:
        seq = self.seq
        self.seq = (self.seq + 1) & 0xFFFF
        return seq

    def _request(self, receiver: int, cmd: tuple[int, int], payload: bytes) -> tuple[int, bytes]:
        seq = self._next_seq()
        self._pending[seq] = (receiver, cmd, self.now)
        return seq, encode_v1(PC_ADDR, receiver, seq, cmd, payload, ack=2)

    def poll(self, now: float) -> list[bytes]:
        self.now = now
        out: list[bytes] = []
        if self._last_heartbeat is None or now - self._last_heartbeat >= self.HEARTBEAT_PERIOD:
            _, pkt = self._request(GOGGLES_CTRL, HEARTBEAT, HEARTBEAT_PAYLOAD)
            out.append(pkt)
            self._last_heartbeat = now
        alive = self.last_reply is not None and now - self.last_reply < self.LOST_AFTER
        if not alive:
            self.ready = False
            self.refused = None
            return out
        if not self.ready and (
            self._last_sim is None or now - self._last_sim >= self.SIM_RETRY_PERIOD
        ):
            if self.identity is None:
                _, pkt = self._request(GOGGLES_VID, IDENTITY, b"\x00")
                out.append(pkt)
            _, pkt = self._request(GOGGLES_CTRL, SIM_MODE, SIM_MODE_PAYLOAD)
            out.append(pkt)
            self._last_sim = now
        # Drop entries that can no longer receive a reply.
        stale = [k for k, (_, _, t) in self._pending.items() if now - t > 5.0]
        for k in stale:
            del self._pending[k]
        return out

    def on_frame(self, frame: DumlFrame) -> None:
        # Only replies; device-initiated requests are ignored by the PC bridge.
        if not frame.response:
            return
        entry = self._pending.get(frame.seq)
        if entry is None:
            return
        receiver, cmd, _ = entry
        if frame.sender != receiver or frame.cmd != cmd:
            return
        del self._pending[frame.seq]
        if cmd == HEARTBEAT:
            if frame.payload[:1] == b"\x00":
                self.last_reply = self.now
        elif cmd == IDENTITY:
            if frame.payload[:1] == b"\x00":
                self.identity = frame.payload[1:].rstrip(b"\x00").decode("ascii", "replace")
        elif cmd == SIM_MODE:
            if frame.payload[:1] == b"\x00":
                self.ready = True
                self.refused = None
            else:
                self.ready = False
                self.refused = frame.payload[:1].hex() if frame.payload else "empty"


def self_test() -> None:
    # CRC and framing vectors from the protocol documentation.
    frame = encode_v1(
        PC_ADDR, GOGGLES_CTRL, 0x1234, SIM_MODE, SIM_MODE_PAYLOAD, ack=2
    )
    assert len(frame) == 17
    back = parse_v1(frame)
    assert back is not None and back.cmd == SIM_MODE and back.seq == 0x1234
    assert back.sender == PC_ADDR and back.receiver == GOGGLES_CTRL
    assert not back.response and back.ack == 2

    # Frames longer than 1023 bytes are rejected.
    try:
        encode_v1(PC_ADDR, GOGGLES_VID, 0, VIDEO, b"x" * (V1_MAX - V1_OVERHEAD + 1), ack=0)
    except ValueError:
        pass
    else:
        raise AssertionError("oversized v1 accepted")

    # Video metadata layout and fragmentation.
    chunk = bytes((i * 7) & 0xFF for i in range(1000))
    packer = VideoPacketizer(seq=0xFFFE)
    pkts = packer.fragment(chunk, 1_800_000_123_456)
    assert len(pkts) == 2 and packer.seq == 0 and packer.fragment_no == 2
    f0, f1 = parse_v1(pkts[0]), parse_v1(pkts[1])
    assert f0 and f1 and f0.cmd == VIDEO and f0.receiver == GOGGLES_VID
    assert f0.ack == 0 and f0.seq == 0xFFFE and f1.seq == 0xFFFF
    h0, h1 = f0.payload[:32], f1.payload[:32]
    assert h0[0] == 0 and h0[1] == 1 and h0[2] == 0 and h0[3] == 0
    assert int.from_bytes(h0[4:8], "little") == 0
    ts = int.from_bytes(h0[8:16], "little", signed=True)
    assert ts == 1_800_000_123_456 - (1 << 32) * ((1_800_000_123_456 + 2**31) // 2**32)
    assert int.from_bytes(h0[16:20], "little") == 32
    assert int.from_bytes(h0[20:24], "little") == 978 and h0[24] == 1
    assert f0.payload[32:] == chunk[:978]
    assert h1[1] == 1 and h1[2] == 1 and int.from_bytes(h1[4:8], "little") == 1
    assert int.from_bytes(h1[20:24], "little") == 22 and h1[24] == 0
    assert f1.payload[32:] == chunk[978:]

    # Cap enforcement.
    try:
        VideoPacketizer().fragment(b"x" * (MAX_FRAME_BYTES + 1), 0)
    except ValueError:
        pass
    else:
        raise AssertionError("oversized frame accepted")

    # Handshake: heartbeat -> identity -> sim mode -> ready; then refusal d6.
    hs = Handshake(0.0)
    out = hs.poll(0.0)
    assert len(out) == 1  # heartbeat only until the device answers
    hb = parse_v1(out[0])
    assert hb and hb.cmd == HEARTBEAT and hb.payload == HEARTBEAT_PAYLOAD
    hs.on_frame(
        DumlFrame(hb.receiver, hb.sender, hb.seq, True, 0, hb.cmd_set, hb.cmd_id, b"\x00")
    )
    out = hs.poll(0.1)
    cmds = [parse_v1(p).cmd for p in out if parse_v1(p)]
    assert IDENTITY in cmds and SIM_MODE in cmds
    id_pkt = next(parse_v1(p) for p in out if parse_v1(p).cmd == IDENTITY)
    hs.on_frame(
        DumlFrame(
            id_pkt.receiver, id_pkt.sender, id_pkt.seq, True, 0,
            id_pkt.cmd_set, id_pkt.cmd_id, b"\x00E3T ZV900 AC\x00",
        )
    )
    sim_pkt = next(parse_v1(p) for p in out if parse_v1(p).cmd == SIM_MODE)
    hs.on_frame(
        DumlFrame(
            sim_pkt.receiver, sim_pkt.sender, sim_pkt.seq, True, 0,
            sim_pkt.cmd_set, sim_pkt.cmd_id, b"\x00",
        )
    )
    assert hs.ready and hs.identity == "E3T ZV900 AC" and hs.refused is None
    # Heartbeat goes silent past LOST_AFTER: ready clears, then a heartbeat reply
    # restores liveness and the next poll retries sim mode (which may answer d6).
    lost_out = hs.poll(2.2)
    assert not hs.ready
    lost_hb = next(parse_v1(p) for p in lost_out if parse_v1(p).cmd == HEARTBEAT)
    hs.on_frame(
        DumlFrame(
            lost_hb.receiver, lost_hb.sender, lost_hb.seq, True, 0,
            lost_hb.cmd_set, lost_hb.cmd_id, b"\x00",
        )
    )
    out = hs.poll(2.25)
    retry = next(parse_v1(p) for p in out if parse_v1(p).cmd == SIM_MODE)
    hs.on_frame(
        DumlFrame(
            retry.receiver, retry.sender, retry.seq, True, 0,
            retry.cmd_set, retry.cmd_id, b"\xd6",
        )
    )
    assert not hs.ready and hs.refused == "d6"

    # Stream resync skips noise and preserves the next frame.
    buf = bytearray(b"\x00\x55garbage" + frame + frame)
    got = list(iter_v1(buf))
    assert len(got) == 2 and all(g.cmd == SIM_MODE for g in got) and not buf


if __name__ == "__main__":
    self_test()
    print("g2_vf_draft self-test: OK")
