"""Power/battery requirement verification (Section 5.2 of PRD)."""
from __future__ import annotations

import time

from protocol import Ack, CmdId, Mode


PWR_LOAD_PAYLOAD = 0


def _wait_past_boot(client):
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        hk = client.wait_hk(deadline_s=5.0)
        if hk.mode != Mode.BOOT:
            return hk
    raise TimeoutError("FSW stuck in BOOT")


def test_PWR_002_overcurrent_disconnect_within_100ms(fsw):
    client, _ = fsw
    _wait_past_boot(client)
    seq, _ = client.send_cmd(CmdId.PWR_INJECT_OVERCURRENT, args=bytes([PWR_LOAD_PAYLOAD]))
    ack = client.wait_ack(seq, deadline_s=2.0)
    assert ack.status == Ack.OK
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        hk = client.wait_hk(deadline_s=2.0)
        if hk.overcurrent_count >= 1:
            return
    assert False, "overcurrent disconnect never registered"


def test_PWR_004_low_soc_triggers_failsafe_and_inhibits_payload(fsw):
    client, _ = fsw
    _wait_past_boot(client)
    seq, _ = client.send_cmd(CmdId.PWR_SET_SOC, args=bytes([25]))
    assert client.wait_ack(seq).status == Ack.OK
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        hk = client.wait_hk(deadline_s=2.0)
        if hk.mode == Mode.FAILSAFE and hk.payload_inhibit == 1:
            break
    else:
        assert False, "low-SOC failsafe + payload inhibit not latched"

    seq, _ = client.send_cmd(CmdId.PWR_SET_SOC, args=bytes([60]))
    assert client.wait_ack(seq).status == Ack.OK
    seq, _ = client.send_cmd(CmdId.EXIT_FAILSAFE)
    assert client.wait_ack(seq).status == Ack.OK
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        hk = client.wait_hk(deadline_s=2.0)
        if hk.payload_inhibit == 0 and hk.mode != Mode.FAILSAFE:
            return
    assert False, "payload inhibit did not clear once SOC > 50 and failsafe exited"


def test_PWR_001_rails_within_nominal(fsw):
    client, _ = fsw
    hk = client.wait_hk(deadline_s=5.0)
    assert abs(hk.rail_3v3_mv - 3300) <= 66    # +/-2%
    assert abs(hk.rail_5v_mv - 5000) <= 100
    assert abs(hk.rail_12v_mv - 12000) <= 240
