"""!
@file
@brief Fixtures shared by the mission_controller and drone_controller test suites.

Each suite's conftest.py imports them (``from shared_fixtures import *``).
"""

import threading

import pytest


@pytest.fixture
def background():
    """Runs ``fn`` every ``period_s`` in a thread until the test ends."""
    stop = threading.Event()
    threads = []

    def start(fn, period_s=0.1):
        def loop():
            while not stop.is_set():
                fn()
                stop.wait(period_s)
        t = threading.Thread(target=loop, daemon=True)
        threads.append(t)
        t.start()

    yield start
    stop.set()
    for t in threads:
        t.join(timeout=1)


@pytest.fixture(autouse=True)
def _logs_in_tmp(tmp_path, monkeypatch):
    """No test writes into the real mission_controller/logs folder."""
    from mission_controller import flight_log
    monkeypatch.setattr(flight_log, "DEFAULT_LOG_DIR", str(tmp_path / "logs"))


@pytest.fixture(autouse=True)
def _on_jetson(monkeypatch):
    """The entry points run on the Jetson only; the tests run anywhere."""
    from mission_controller import run_flight
    monkeypatch.setattr(run_flight, "on_jetson", lambda: True)


## Exported to each conftest.py.
__all__ = ["background", "_logs_in_tmp", "_on_jetson"]
