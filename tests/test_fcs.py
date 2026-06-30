"""FCS requirement verification (Section 5.3 of PRD).

The PRD's wall-clock targets assume flight dynamics; the host sim uses
compressed time constants so tests finish in seconds. Budgets checked here
verify FSW behaviour (convergence, motor-command saturation detection,
reorient completion), not full vehicle flight dynamics.
"""
from __future__ import annotations

import struct
import time

from protocol import Ack, FcsPhase, CmdId, Mode


def _wait_past_boot(client):
    for _ in range(40):
        hk = client.wait_hk(deadline_s=5.0)
        if hk.mode != Mode.BOOT:
            return hk
    raise TimeoutError("FSW stuck in BOOT")


def _enable_diag(client, timeout_s=30):
    args = bytes([1]) + struct.pack(">I", timeout_s)
    seq, _ = client.send_cmd(CmdId.SET_DIAG_MODE, args=args)
    assert client.wait_ack(seq).status == Ack.OK


def _set_i32(cmd_client, cmd_id, value, **kw):
    return cmd_client.send_cmd(cmd_id, args=struct.pack(">i", value), **kw)


def test_FCS_001_att_est_under_0_05_deg_in_hold(fsw):
    """FCS-001: attitude-hold estimate error < 0.05° (50000 µdeg)."""
    client, _ = fsw
    _wait_past_boot(client)
    seq, _ = client.send_cmd(CmdId.FCS_HOLD)
    assert client.wait_ack(seq).status == Ack.OK
    deadline = time.monotonic() + 10.0
    best = None
    while time.monotonic() < deadline:
        hk = client.wait_hk(deadline_s=2.0)
        best = hk.att_est_udeg if best is None else min(best, hk.att_est_udeg)
        if hk.fcs_phase == FcsPhase.HOLD and hk.att_est_udeg < 50_000:
            return
    assert False, f"attitude-hold estimate never below 0.05° (best {best} µdeg)"


def test_FCS_002_att_ctrl_under_0_1_deg_during_flight(fsw):
    """FCS-002: attitude-hold control error < 0.1° (100000 µdeg) during flight."""
    client, _ = fsw
    _wait_past_boot(client)
    seq, _ = client.send_cmd(CmdId.FCS_HOLD)
    assert client.wait_ack(seq).status == Ack.OK
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        hk = client.wait_hk(deadline_s=2.0)
        if hk.att_ctrl_udeg < 100_000:
            return
    assert False, f"attitude control error never converged (last {hk.att_ctrl_udeg} µdeg)"


def test_FCS_003_reorient_30deg_within_budget(fsw):
    """FCS-003: reorient through 30° within 90 s budget."""
    client, _ = fsw
    _wait_past_boot(client)
    seq, _ = _set_i32(client, CmdId.FCS_REORIENT, 30_000)   # 30.000°
    assert client.wait_ack(seq).status == Ack.OK
    start = time.monotonic()
    deadline = start + 90.0
    while time.monotonic() < deadline:
        hk = client.wait_hk(deadline_s=2.0)
        if hk.reorient_remaining_mdeg == 0 and hk.fcs_phase != FcsPhase.REORIENT:
            elapsed = time.monotonic() - start
            assert elapsed <= 90.0, f"reorient took {elapsed:.1f} s"
            return
    assert False, "reorient never completed within 90 s"


def test_FCS_004_recover_from_10dps_to_below_1dps(fsw):
    """FCS-004: rate-damp / auto-level from 10°/s to < 1°/s after a disturbance."""
    client, _ = fsw
    _wait_past_boot(client)
    _enable_diag(client)
    seq, _ = _set_i32(client, CmdId.FCS_SET_RATE, 10_000)  # 10°/s → 10000 mdps
    assert client.wait_ack(seq).status == Ack.OK
    saw_recover = False
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        hk = client.wait_hk(deadline_s=2.0)
        if hk.fcs_phase == FcsPhase.RECOVER:
            saw_recover = True
        if abs(hk.body_rate_mdps) < 1000:
            assert saw_recover, "FSW did not enter RECOVER phase despite 10°/s input"
            return
    assert False, f"body rate never fell below 1°/s (last {hk.body_rate_mdps} mdps)"


def test_FCS_005_motor_saturation_triggers_desat(fsw):
    """FCS-005: motor-command saturation auto-triggers desaturation recovery."""
    client, _ = fsw
    _wait_past_boot(client)
    _enable_diag(client)
    # Drive motor 0 past saturation (200 >> 40 threshold) so the desat phase
    # lasts long enough to catch in telemetry even at sim tau=0.4 s.
    args = bytes([0]) + struct.pack(">i", 200)
    seq, _ = client.send_cmd(CmdId.FCS_SET_MOTOR, args=args)
    assert client.wait_ack(seq).status == Ack.OK
    saw_desat = False
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        hk = client.wait_hk(deadline_s=2.0)
        if hk.fcs_phase == FcsPhase.DESAT:
            saw_desat = True
        if hk.motor_sat_events >= 1 and saw_desat and hk.fcs_phase != FcsPhase.DESAT:
            return
    assert False, (
        f"saturation not handled (events={hk.motor_sat_events}, "
        f"phase={FcsPhase(hk.fcs_phase).name}, saw_desat={saw_desat})"
    )
