#!/usr/bin/env python3
"""Regression tests for RosV2Bridge._kill_proc_unlocked process-group reaping."""
from __future__ import annotations

import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.web_ui.v2_bridge import RosV2Bridge


def _pid_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    # Treat unreaped zombie as dead if /proc/<pid>/stat reports 'Z'.
    try:
        stat = Path(f"/proc/{pid}/stat").read_text(encoding="utf-8")
        state = stat.rsplit(")", 1)[1].strip().split()[0]
        return state != "Z"
    except Exception:
        return False


def _pgid_alive(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False


def _force_cleanup(pgid: int, child_pid: int | None = None) -> None:
    own = os.getpgrp()
    if pgid > 0 and pgid != own:
        try:
            os.killpg(pgid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    if child_pid and child_pid > 0:
        try:
            os.kill(child_pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def _spawn_leader_and_child(parent_code: str, child_code: str) -> tuple[subprocess.Popen, int]:
    launcher = f"""
import os, signal, subprocess, sys, time
child = subprocess.Popen([sys.executable, "-c", {child_code!r}])
print(child.pid, flush=True)
{parent_code}
"""
    proc = subprocess.Popen(
        [sys.executable, "-c", launcher],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        preexec_fn=os.setsid,
    )
    assert proc.stdout is not None
    line = proc.stdout.readline().strip()
    assert line.isdigit(), f"Failed to read child pid, got {line!r}"
    child_pid = int(line)
    # Wait briefly for child to install its signal handlers.
    time.sleep(0.15)
    assert _pid_alive(child_pid), f"Child {child_pid} exited prematurely"
    assert os.getpgid(child_pid) == proc.pid
    return proc, child_pid


def test_parent_exits_on_sigterm_while_child_ignores_sigint_and_sigterm() -> None:
    """Reproduces ros2 launch exiting on SIGTERM while a deadlocked child survives in pgid."""
    child_code = """
import signal, time
signal.signal(signal.SIGINT, signal.SIG_IGN)
signal.signal(signal.SIGTERM, signal.SIG_IGN)
while True:
    time.sleep(1.0)
"""
    parent_code = """
signal.signal(signal.SIGINT, signal.SIG_IGN)
signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
while True:
    time.sleep(1.0)
"""
    proc, child_pid = _spawn_leader_and_child(parent_code, child_code)
    pgid = proc.pid
    try:
        t0 = time.monotonic()
        RosV2Bridge._kill_proc_unlocked(
            proc,
            sigint_timeout=0.3,
            sigterm_timeout=0.3,
            sigkill_timeout=2.0,
            post_exit_grace=0.15,
        )
        elapsed = time.monotonic() - t0
        assert proc.poll() is not None, "Leader process should have exited"
        assert not _pid_alive(child_pid), f"Stubborn child {child_pid} leaked after SIGTERM leader exit"
        assert not _pgid_alive(pgid), f"Process group {pgid} still has live members"
        assert elapsed < 3.0, f"Unexpectedly slow cleanup: {elapsed:.2f}s"
        print(f"[PASS] Case 1: leader exited on SIGTERM, stubborn child {child_pid} reaped via SIGKILL ({elapsed:.2f}s)")
    finally:
        _force_cleanup(pgid, child_pid)


def test_parent_exits_on_sigint_while_child_ignores_sigint_and_sigterm() -> None:
    """Leader exits immediately on SIGINT while stubborn child ignores SIGINT and SIGTERM."""
    child_code = """
import signal, time
signal.signal(signal.SIGINT, signal.SIG_IGN)
signal.signal(signal.SIGTERM, signal.SIG_IGN)
while True:
    time.sleep(1.0)
"""
    parent_code = """
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
while True:
    time.sleep(1.0)
"""
    proc, child_pid = _spawn_leader_and_child(parent_code, child_code)
    pgid = proc.pid
    try:
        t0 = time.monotonic()
        RosV2Bridge._kill_proc_unlocked(
            proc,
            sigint_timeout=2.0,
            sigterm_timeout=0.3,
            sigkill_timeout=2.0,
            post_exit_grace=0.2,
        )
        elapsed = time.monotonic() - t0
        assert proc.poll() is not None
        assert not _pid_alive(child_pid), f"Stubborn child {child_pid} leaked after SIGINT leader exit"
        assert not _pgid_alive(pgid), f"Process group {pgid} still alive"
        assert elapsed < 2.0, f"Should not wait full sigint_timeout after leader exit: {elapsed:.2f}s"
        print(f"[PASS] Case 2: leader exited on SIGINT, stubborn child {child_pid} escalated & reaped ({elapsed:.2f}s)")
    finally:
        _force_cleanup(pgid, child_pid)


def test_leader_already_exited_with_surviving_stubborn_child() -> None:
    """Leader already exited before _kill_proc_unlocked is invoked, leaving stubborn child in pgid."""
    child_code = """
import signal, time
signal.signal(signal.SIGINT, signal.SIG_IGN)
signal.signal(signal.SIGTERM, signal.SIG_IGN)
while True:
    time.sleep(1.0)
"""
    parent_code = """
sys.exit(0)
"""
    proc, child_pid = _spawn_leader_and_child(parent_code, child_code)
    pgid = proc.pid
    try:
        proc.wait(timeout=2.0)
        assert proc.poll() is not None
        assert _pid_alive(child_pid) and _pgid_alive(pgid)
        t0 = time.monotonic()
        RosV2Bridge._kill_proc_unlocked(
            proc,
            sigint_timeout=0.3,
            sigterm_timeout=0.3,
            sigkill_timeout=2.0,
            post_exit_grace=0.15,
        )
        elapsed = time.monotonic() - t0
        assert not _pid_alive(child_pid), f"Orphan child {child_pid} survived after dead-leader cleanup"
        assert not _pgid_alive(pgid), f"Orphan process group {pgid} survived"
        print(f"[PASS] Case 3: dead leader + stubborn orphan {child_pid} escalated SIGTERM->SIGKILL ({elapsed:.2f}s)")
    finally:
        _force_cleanup(pgid, child_pid)


def test_well_behaved_child_exits_gracefully_after_leader() -> None:
    """Well-behaved child finishing slightly after leader on SIGINT is allowed to exit gracefully."""
    with tempfile.TemporaryDirectory() as tmpdir:
        marker = Path(tmpdir) / "graceful.txt"
        child_code = f"""
import pathlib, signal, sys, time
def _on_int(*_):
    time.sleep(0.15)
    pathlib.Path({str(marker)!r}).write_text("graceful_sigint", encoding="utf-8")
    sys.exit(0)
signal.signal(signal.SIGINT, _on_int)
while True:
    time.sleep(1.0)
"""
        parent_code = """
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
while True:
    time.sleep(1.0)
"""
        proc, child_pid = _spawn_leader_and_child(parent_code, child_code)
        pgid = proc.pid
        try:
            RosV2Bridge._kill_proc_unlocked(
                proc,
                sigint_timeout=2.0,
                sigterm_timeout=1.0,
                sigkill_timeout=2.0,
                post_exit_grace=0.8,
            )
            assert proc.poll() is not None
            assert not _pid_alive(child_pid)
            assert not _pgid_alive(pgid)
            assert marker.is_file() and marker.read_text(encoding="utf-8") == "graceful_sigint", (
                "Well-behaved child did not get grace period to finish SIGINT handler"
            )
            print("[PASS] Case 4: well-behaved child completed graceful SIGINT handler after leader exited")
        finally:
            _force_cleanup(pgid, child_pid)


def test_never_signals_own_process_group() -> None:
    """Safety guard: a child sharing the caller's process group must never trigger killpg on caller."""
    child = subprocess.Popen(
        [sys.executable, "-c", "import time; time.sleep(30)"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    try:
        assert os.getpgid(child.pid) == os.getpgrp()
        RosV2Bridge._kill_proc_unlocked(
            child,
            sigint_timeout=0.5,
            sigterm_timeout=0.5,
            sigkill_timeout=1.0,
        )
        assert child.poll() is not None, "Non-session child should still be terminated directly"
        print("[PASS] Case 5: own process group guard verified (caller intact, child terminated)")
    finally:
        if child.poll() is None:
            child.kill()
            child.wait(timeout=2.0)


def main() -> int:
    test_parent_exits_on_sigterm_while_child_ignores_sigint_and_sigterm()
    test_parent_exits_on_sigint_while_child_ignores_sigint_and_sigterm()
    test_leader_already_exited_with_surviving_stubborn_child()
    test_well_behaved_child_exits_gracefully_after_leader()
    test_never_signals_own_process_group()
    print("PROCESS_GROUP_REAPING_TESTS_PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
