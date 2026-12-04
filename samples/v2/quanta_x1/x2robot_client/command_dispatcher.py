"""Non-blocking latest-command dispatch for synchronous robot SDK calls."""

from __future__ import annotations

import threading
import time
from collections.abc import Callable
from typing import Any


_EMPTY = object()


class CommandDispatchError(RuntimeError):
    """Raised in the control thread when an SDK command worker fails."""


class LatestCommandWorker:
    """Run one blocking SDK handler without blocking the control loop.

    At most one pending command is retained. If the control loop submits faster
    than the SDK can complete RPCs, stale intermediate commands are replaced by
    the newest one instead of building an ever-growing latency backlog.
    """

    def __init__(self, name: str, handler: Callable[[Any], Any]):
        self.name = name
        self._handler = handler
        self._condition = threading.Condition()
        self._pending: Any = _EMPTY
        self._busy = False
        self._stopping = False
        self._closed = False
        self._error: BaseException | None = None
        self._thread = threading.Thread(
            target=self._run,
            name=f"x2robot-{name}-commands",
            daemon=True,
        )
        self._thread.start()

    def submit(self, command: Any) -> None:
        with self._condition:
            self._raise_if_failed()
            if self._stopping or self._closed:
                raise RuntimeError(f"command worker {self.name!r} is closed")
            self._pending = command
            self._condition.notify()

    def flush(self, timeout: float | None = None) -> None:
        deadline = None if timeout is None else time.monotonic() + timeout
        with self._condition:
            while (self._pending is not _EMPTY or self._busy) and self._error is None:
                remaining = None if deadline is None else deadline - time.monotonic()
                if remaining is not None and remaining <= 0:
                    raise TimeoutError(
                        f"timed out waiting for command worker {self.name!r}"
                    )
                self._condition.wait(remaining)
            self._raise_if_failed()

    def close(self, timeout: float = 2.0) -> None:
        with self._condition:
            if self._closed:
                return
            self._stopping = True
            self._condition.notify()
        self._thread.join(timeout)
        with self._condition:
            self._closed = True
            if self._thread.is_alive():
                raise TimeoutError(
                    f"timed out stopping command worker {self.name!r}"
                )
            self._raise_if_failed()

    def _raise_if_failed(self) -> None:
        if self._error is not None:
            raise CommandDispatchError(
                f"SDK command worker {self.name!r} failed"
            ) from self._error

    def _run(self) -> None:
        while True:
            with self._condition:
                while self._pending is _EMPTY and not self._stopping:
                    self._condition.wait()
                if self._pending is _EMPTY and self._stopping:
                    return
                command = self._pending
                self._pending = _EMPTY
                self._busy = True

            try:
                result = self._handler(command)
                if not result.is_success:
                    raise RuntimeError(
                        f"{self.name} command failed: {result.error} (request_id={result.request_id})"
                    )
            except BaseException as exc:
                with self._condition:
                    self._error = exc
                    self._pending = _EMPTY
            finally:
                with self._condition:
                    self._busy = False
                    self._condition.notify_all()


class LatestCommandDispatcher:
    """Own one latest-command worker per independent robot actuator."""

    def __init__(self, handlers: dict[str, Callable[[Any], Any]]):
        self._workers = {
            name: LatestCommandWorker(name, handler)
            for name, handler in handlers.items()
        }
        self._closed = False

    def submit(self, name: str, command: Any) -> None:
        self._workers[name].submit(command)

    def flush(self, timeout: float | None = None) -> None:
        deadline = None if timeout is None else time.monotonic() + timeout
        for worker in self._workers.values():
            remaining = None if deadline is None else max(0.0, deadline - time.monotonic())
            worker.flush(remaining)

    def close(self, timeout: float = 2.0) -> None:
        if self._closed:
            return
        self._closed = True
        deadline = time.monotonic() + timeout
        first_error: BaseException | None = None
        for worker in self._workers.values():
            try:
                worker.close(max(0.0, deadline - time.monotonic()))
            except BaseException as exc:
                if first_error is None:
                    first_error = exc
        if first_error is not None:
            raise first_error
