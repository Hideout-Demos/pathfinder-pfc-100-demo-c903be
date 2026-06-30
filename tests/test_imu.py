"""IMU driver LLR verification.

Covers:
    PFC-LLR-0026 - imu_on_drdy stores latest DRDY timestamp; a successful
                      decode clears g_latest.stale and sets g_have_sample.
    PFC-LLR-0027 - imu_decode_sample scales gyro raw bytes by
                      IMU_GYRO_LSB_TO_MDPS (70) into gyro_mdps[0..2].
    PFC-LLR-0035 - imu_decode_sample rejects samples whose status-word
                      data-ready bit (bit 15) is clear.
    PFC-LLR-0036 - imu_tick edge-triggered stale watchdog at 100 ms.

The IMU driver (fsw/subsystems/imu.c) is not yet implemented; these tests
encode the LLR contract and will fail until the driver and the matching
protocol.py extensions land. The wire-format constants below MUST be kept
in lockstep with the driver-side definitions when they are added.
"""
from __future__ import annotations

import struct
import time
from dataclasses import dataclass

from protocol import Ack, CmdId, FrameType, HK_WIRE_SIZE, Mode, decode_hk

# --- IMU wire-format placeholders (align with driver implementation) -------
# Command IDs continue after CmdId.FCS_HOLD = 0x0C.
CMD_IMU_INJECT_DRDY = 0x0D    # argless; FSW latches its own monotonic clock
CMD_IMU_INJECT_SAMPLE = 0x0E  # args = 14-byte raw SPI burst

# From PFC-LLR-0027 / PFC-HLR-0038.
IMU_GYRO_LSB_TO_MDPS = 70
# From PFC-LLR-0036.
IMU_DRDY_TIMEOUT_US = 100_000

# Layout of the IMU fields appended to the standard 73-byte HK record.
# Order: u8 stale, i32 gyro_x_mdps, i32 gyro_y_mdps, i32 gyro_z_mdps,
#        u32 decode_error_count, u32 fault_count.
IMU_EXT_FMT = ">BiiiII"
IMU_EXT_SIZE = struct.calcsize(IMU_EXT_FMT)  # 21 bytes


@dataclass
class ImuExt:
    stale: int
    gyro_x_mdps: int
    gyro_y_mdps: int
    gyro_z_mdps: int
    decode_error_count: int
    fault_count: int


def _decode_imu_ext(payload: bytes) -> ImuExt:
    tail = payload[HK_WIRE_SIZE:HK_WIRE_SIZE + IMU_EXT_SIZE]
    assert len(tail) == IMU_EXT_SIZE, (
        f"HK missing IMU extension (got {len(payload)} bytes, "
        f"need {HK_WIRE_SIZE + IMU_EXT_SIZE})"
    )
    return ImuExt(*struct.unpack(IMU_EXT_FMT, tail))


def _wait_hk_with_imu(client, deadline_s: float = 5.0):
    """Return (HK, ImuExt) from the next telemetry frame."""
    def pred(f):
        return f.payload if f.type == FrameType.TLM else None
    payload = client.recv_until(pred, deadline_s)
    return decode_hk(payload), _decode_imu_ext(payload)


def _wait_past_boot(client):
    for _ in range(40):
        hk, _ = _wait_hk_with_imu(client, deadline_s=5.0)
        if hk.mode != Mode.BOOT:
            return hk
    raise TimeoutError("FSW stuck in BOOT")


def _build_burst(gx: int, gy: int, gz: int, *, data_ready: bool = True) -> bytes:
    """14-byte SPI burst: 3x BE int16 gyro, 6 reserved, BE u16 status."""
    status = 0x8000 if data_ready else 0x0000
    return struct.pack(">hhh", gx, gy, gz) + b"\x00" * 6 + struct.pack(">H", status)


def _inject_drdy(client):
    seq, _ = client.send_cmd(CMD_IMU_INJECT_DRDY)
    assert client.wait_ack(seq).status == Ack.OK


def _inject_sample(client, burst: bytes, expect: Ack = Ack.OK):
    seq, _ = client.send_cmd(CMD_IMU_INJECT_SAMPLE, args=burst)
    assert client.wait_ack(seq).status == expect


def test_LLR_0026_drdy_clears_stale_after_sample(fsw):
    """LLR-0026: DRDY timestamp + valid decode clears the stale flag."""
    client, _ = fsw
    _wait_past_boot(client)

    # Force the watchdog to mark the IMU stale (no DRDY yet, > 100 ms wait).
    time.sleep(0.2)
    _, ext = _wait_hk_with_imu(client)
    assert ext.stale == 1, f"expected stale=1 before any DRDY, got {ext.stale}"

    _inject_drdy(client)
    _inject_sample(client, _build_burst(100, -200, 300))

    _, ext_after = _wait_hk_with_imu(client)
    assert ext_after.stale == 0, (
        f"stale flag did not clear after DRDY+sample (stale={ext_after.stale})"
    )


def test_LLR_0027_decode_scales_gyro_correctly(fsw):
    """LLR-0027: each gyro axis is raw_int16 * IMU_GYRO_LSB_TO_MDPS."""
    client, _ = fsw
    _wait_past_boot(client)

    raw = (100, -250, 32_000)  # int16, includes negative and near-max
    _inject_drdy(client)
    _inject_sample(client, _build_burst(*raw))

    _, ext = _wait_hk_with_imu(client)
    expected = tuple(r * IMU_GYRO_LSB_TO_MDPS for r in raw)
    actual = (ext.gyro_x_mdps, ext.gyro_y_mdps, ext.gyro_z_mdps)
    assert actual == expected, f"gyro decode mismatch: got {actual}, expected {expected}"


def test_LLR_0035_decode_rejects_bad_status_word(fsw):
    """LLR-0035: data-ready bit clear → decode_error_count++, gyro unchanged."""
    client, _ = fsw
    _wait_past_boot(client)

    # Establish a known-good baseline.
    baseline_raw = (1_000, 2_000, 3_000)
    _inject_drdy(client)
    _inject_sample(client, _build_burst(*baseline_raw))
    _, baseline = _wait_hk_with_imu(client)
    expected_gyro = tuple(r * IMU_GYRO_LSB_TO_MDPS for r in baseline_raw)
    assert (baseline.gyro_x_mdps, baseline.gyro_y_mdps, baseline.gyro_z_mdps) == expected_gyro

    # Inject a sample whose status word has bit 15 clear.
    _inject_drdy(client)
    bad = _build_burst(7_777, 8_888, 9_999, data_ready=False)
    _inject_sample(client, bad)

    _, after = _wait_hk_with_imu(client)
    assert after.decode_error_count == baseline.decode_error_count + 1, (
        f"decode_error_count did not advance "
        f"({baseline.decode_error_count} -> {after.decode_error_count})"
    )
    assert (after.gyro_x_mdps, after.gyro_y_mdps, after.gyro_z_mdps) == expected_gyro, (
        "gyro values mutated after a rejected sample"
    )


def test_LLR_0036_stale_watchdog_after_100ms(fsw):
    """LLR-0036: edge-triggered fault counter on each new stale crossing."""
    client, _ = fsw
    _wait_past_boot(client)

    # Seed a valid sample so g_have_sample is true (otherwise imu_tick is a no-op).
    _inject_drdy(client)
    _inject_sample(client, _build_burst(0, 0, 0))
    _, seeded = _wait_hk_with_imu(client)
    assert seeded.stale == 0, "sample did not clear stale flag"
    base_fault = seeded.fault_count

    # First stale crossing: no DRDY for > 100 ms, fault_count must rise by exactly 1.
    time.sleep(0.25)
    _, first = _wait_hk_with_imu(client)
    assert first.stale == 1, "stale flag did not assert after 100 ms without DRDY"
    assert first.fault_count == base_fault + 1, (
        f"fault_count after first crossing: expected {base_fault + 1}, "
        f"got {first.fault_count}"
    )

    # While IMU stays dead the counter must not climb again.
    time.sleep(0.25)
    _, held = _wait_hk_with_imu(client)
    assert held.fault_count == first.fault_count, (
        f"fault_count incremented while IMU stayed dead "
        f"({first.fault_count} -> {held.fault_count})"
    )

    # Fresh DRDY edge re-arms the watchdog; next crossing must increment again.
    _inject_drdy(client)
    _inject_sample(client, _build_burst(0, 0, 0))
    _wait_hk_with_imu(client)  # let stale clear

    time.sleep(0.25)
    _, second = _wait_hk_with_imu(client)
    assert second.stale == 1, "stale flag did not re-assert after second timeout"
    assert second.fault_count == held.fault_count + 1, (
        f"fault_count after re-armed crossing: expected {held.fault_count + 1}, "
        f"got {second.fault_count}"
    )
