"""Pathfinder PFC-100 wire protocol: frame codec, HMAC, housekeeping decode."""
from __future__ import annotations

import enum
import hmac
import hashlib
import socket
import struct
import time
from dataclasses import dataclass

MAGIC = b"\xEE\x01"
HMAC_KEY = bytes([
    0xA1, 0x55, 0x10, 0x8B, 0xE7, 0xD2, 0x44, 0x9C,
    0x30, 0xAE, 0xBF, 0x02, 0x4D, 0x7C, 0x91, 0x6E,
    0x55, 0x21, 0x0C, 0xFA, 0xB4, 0x88, 0x10, 0x01,
    0x9E, 0x3F, 0x72, 0xCD, 0x44, 0xA7, 0x5B, 0x20,
])

HDR_LEN = 7
HMAC_LEN = 32
HK_WIRE_SIZE = 73


class FrameType(enum.IntEnum):
    CMD = 0x01
    TLM = 0x02
    ACK = 0x03


class CmdId(enum.IntEnum):
    NOP = 0x01
    SET_MODE = 0x02
    REQUEST_TLM = 0x03
    PWR_INJECT_OVERCURRENT = 0x04
    PWR_SET_SOC = 0x05
    INJECT_FAULT = 0x06
    SET_DIAG_MODE = 0x07
    EXIT_FAILSAFE = 0x08
    FCS_SET_RATE = 0x09
    FCS_REORIENT = 0x0A
    FCS_SET_MOTOR = 0x0B
    FCS_HOLD = 0x0C


class FcsPhase(enum.IntEnum):
    IDLE = 0
    RECOVER = 1
    STABILIZE = 2
    HOLD = 3
    DESAT = 4
    REORIENT = 5


class Mode(enum.IntEnum):
    BOOT = 0
    CALIBRATING = 1
    FAILSAFE = 2
    DISARMED = 3
    FLIGHT = 4
    RTH = 5
    SELFTEST = 6


class Ack(enum.IntEnum):
    OK = 0
    AUTH_FAIL = 1
    REPLAY = 2
    INVALID = 3
    REJECTED = 4


@dataclass
class HK:
    utc_us: int
    mono_us: int
    mode: int
    soc_pct: int
    rail_3v3_mv: int
    rail_5v_mv: int
    rail_12v_mv: int
    loop_count: int
    loop_jitter_max_us: int
    fault_count: int
    overcurrent_count: int
    payload_inhibit: int
    failsafe_latched: int
    boot_to_cmd_ms: int
    last_cmd_counter: int
    body_rate_mdps: int
    att_est_udeg: int
    att_ctrl_udeg: int
    reorient_remaining_mdeg: int
    motor_sat_events: int
    fcs_phase: int


@dataclass
class AckMsg:
    seq: int
    counter: int
    status: Ack


@dataclass
class Frame:
    type: FrameType
    seq: int
    payload: bytes


def _pack_header(ftype: int, seq: int, plen: int) -> bytes:
    return MAGIC + struct.pack(">BHH", ftype, seq, plen)


def build_cmd(seq: int, cmd_id: CmdId, counter: int, exec_us: int = 0,
              args: bytes = b"") -> bytes:
    payload = struct.pack(">BQQ", cmd_id, counter, exec_us) + args
    hdr = _pack_header(FrameType.CMD, seq, len(payload))
    mac = hmac.new(HMAC_KEY, hdr + payload, hashlib.sha256).digest()
    return hdr + payload + mac


def parse_frames(buf: bytes) -> tuple[list[Frame], bytes]:
    frames: list[Frame] = []
    off = 0
    while off + HDR_LEN <= len(buf):
        if buf[off:off + 2] != MAGIC:
            off += 1
            continue
        ftype = buf[off + 2]
        seq = struct.unpack(">H", buf[off + 3:off + 5])[0]
        plen = struct.unpack(">H", buf[off + 5:off + 7])[0]
        need = HDR_LEN + plen + (HMAC_LEN if ftype == FrameType.CMD else 0)
        if off + need > len(buf):
            break
        payload = bytes(buf[off + HDR_LEN:off + HDR_LEN + plen])
        frames.append(Frame(FrameType(ftype), seq, payload))
        off += need
    return frames, buf[off:]


def decode_hk(p: bytes) -> HK:
    assert len(p) >= HK_WIRE_SIZE, f"HK too short: {len(p)}"
    (utc, mono) = struct.unpack(">QQ", p[0:16])
    mode, soc = p[16], p[17]
    (r3, r5, r12) = struct.unpack(">HHH", p[18:24])
    (loop, jit, fault, oc) = struct.unpack(">IIII", p[24:40])
    pi, failsafe = p[40], p[41]
    (boot_ms,) = struct.unpack(">I", p[42:46])
    (last_ctr,) = struct.unpack(">Q", p[46:54])
    (rate_mdps,) = struct.unpack(">i", p[54:58])
    (att_est, att_ctrl) = struct.unpack(">II", p[58:66])
    (reorient_mdeg,) = struct.unpack(">i", p[66:70])
    (sat_events,) = struct.unpack(">H", p[70:72])
    fcs_ph = p[72]
    return HK(utc, mono, mode, soc, r3, r5, r12, loop, jit, fault, oc, pi, failsafe,
              boot_ms, last_ctr, rate_mdps, att_est, att_ctrl, reorient_mdeg, sat_events, fcs_ph)


def decode_ack(p: bytes) -> AckMsg:
    assert len(p) >= 11, f"ACK too short: {len(p)}"
    seq = struct.unpack(">H", p[0:2])[0]
    counter = struct.unpack(">Q", p[2:10])[0]
    status = Ack(p[10])
    return AckMsg(seq, counter, status)


class Client:
    """Thin socket client with frame parsing and helpers for tests."""

    def __init__(self, host: str, port: int, timeout: float = 5.0) -> None:
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        self._buf = b""
        self._seq = 1
        self._counter = int(time.time())

    def close(self) -> None:
        self.sock.close()

    def next_seq(self) -> int:
        s = self._seq
        self._seq = (self._seq + 1) & 0xFFFF
        return s

    def next_counter(self) -> int:
        self._counter += 1
        return self._counter

    def send_cmd(self, cmd_id: CmdId, *, args: bytes = b"", exec_us: int = 0,
                 counter: int | None = None, seq: int | None = None,
                 hmac_override: bytes | None = None) -> tuple[int, int]:
        s = self.next_seq() if seq is None else seq
        c = self.next_counter() if counter is None else counter
        frame = build_cmd(s, cmd_id, c, exec_us, args)
        if hmac_override is not None:
            frame = frame[:-HMAC_LEN] + hmac_override
        self.sock.sendall(frame)
        return s, c

    def recv_until(self, predicate, deadline_s: float):
        end = time.monotonic() + deadline_s
        while time.monotonic() < end:
            remaining = end - time.monotonic()
            self.sock.settimeout(max(0.05, remaining))
            try:
                chunk = self.sock.recv(8192)
            except socket.timeout:
                continue
            if not chunk:
                raise ConnectionError("fsw closed socket")
            self._buf += chunk
            frames, self._buf = parse_frames(self._buf)
            for f in frames:
                result = predicate(f)
                if result is not None:
                    return result
        raise TimeoutError("predicate never matched")

    def wait_hk(self, deadline_s: float = 5.0) -> HK:
        return self.recv_until(
            lambda f: decode_hk(f.payload) if f.type == FrameType.TLM else None,
            deadline_s,
        )

    def wait_ack(self, seq: int, deadline_s: float = 5.0) -> AckMsg:
        def pred(f):
            if f.type != FrameType.ACK:
                return None
            a = decode_ack(f.payload)
            return a if a.seq == seq else None
        return self.recv_until(pred, deadline_s)

    def collect_hk(self, n: int, deadline_s: float = 30.0) -> list[HK]:
        out: list[HK] = []
        def pred(f):
            if f.type == FrameType.TLM:
                out.append(decode_hk(f.payload))
                if len(out) >= n:
                    return out
            return None
        return self.recv_until(pred, deadline_s)
