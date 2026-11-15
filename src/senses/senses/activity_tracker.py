"""Thread-safe activity timing for a local conversation."""

import threading
import time


class ActivityTracker:
    def __init__(self):
        self._lock = threading.Lock()
        self._last_activity = time.monotonic()

    def mark(self) -> None:
        with self._lock:
            self._last_activity = time.monotonic()

    def idle_seconds(self) -> float:
        with self._lock:
            return time.monotonic() - self._last_activity
