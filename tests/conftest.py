"""Fixtures: spawn fsw_host, connect a Client, tear down cleanly."""
from __future__ import annotations

import os
import signal
import socket
import subprocess
import time
from pathlib import Path

import pytest

from protocol import Client

REPO = Path(__file__).resolve().parent.parent
FSW_BIN = REPO / "build" / "fsw_host"


def _pick_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _wait_listening(port: int, deadline_s: float = 5.0) -> None:
    end = time.monotonic() + deadline_s
    while time.monotonic() < end:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.1) as s:
                return
        except (ConnectionRefusedError, OSError):
            time.sleep(0.02)
    raise TimeoutError(f"fsw_host never listened on {port}")


@pytest.fixture
def fsw(tmp_path):
    if not FSW_BIN.exists():
        pytest.fail(f"fsw_host not built. Run: cmake --build {REPO}/build")
    port = _pick_port()
    log = open(tmp_path / "fsw.log", "wb")
    proc = subprocess.Popen(
        [str(FSW_BIN), "--port", str(port)],
        stdout=log, stderr=log,
        preexec_fn=os.setsid,
    )
    try:
        _wait_listening(port)
        client = Client("127.0.0.1", port)
        try:
            yield client, proc
        finally:
            client.close()
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=2)
        except Exception:
            proc.kill()
            proc.wait(timeout=2)
        log.close()
