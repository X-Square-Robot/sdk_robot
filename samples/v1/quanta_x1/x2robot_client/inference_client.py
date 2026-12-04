#!/usr/bin/env python3
"""
Example client for Wall-X model server with sync support.

This script demonstrates how to connect to a Wall-X server and request
action predictions from observations in both sync and async contexts.
"""

import asyncio
import logging
import threading
from typing import Dict

try:
    import msgpack
    import msgpack_numpy as m

    m.patch()
except ImportError:
    print("Please install msgpack-numpy: pip install msgpack-numpy")
    exit(1)

try:
    import websockets
except ImportError:
    print("Please install websockets: pip install websockets")
    exit(1)

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class RobotClient:
    """Client for connecting to Wall-X model server."""

    def __init__(self, uri: str = "ws://localhost:8000"):
        """Initialize client.

        Args:
            uri: WebSocket URI of the server (e.g., ws://localhost:8000)
        """
        self.uri = uri
        self.websocket = None
        self.metadata = None
        self._loop = None
        self._thread = None
        # Bounds both the WebSocket handshake and the wait for the server's
        # metadata frame. A healthy server answers in ~200ms.
        self._open_timeout = 10.0

    async def connect(self):
        """Connect to the server and receive metadata.

        Retries once. Two failure modes make a single attempt unreliable:

        - The handshake times out because the server's event loop is busy, so it
          cannot send the 101 response before the client gives up.
        - The handshake succeeds (server logs "connection open") but metadata
          never arrives, because a stale session from a previous run still holds
          the model slot. Aborting that connection makes the server release it
          through its connection-error path, so the next attempt gets metadata.
        """
        last_exc = None
        for attempt in range(2):
            logger.info(f"Connecting to {self.uri}... (attempt {attempt + 1}/2)")
            try:
                self.websocket = await websockets.connect(
                    self.uri,
                    # Pings must stay disabled: the server does not answer them
                    # while an inference occupies the GPU, so keepalive would
                    # kill the connection mid-request.
                    ping_interval=None,
                    ping_timeout=None,
                    open_timeout=self._open_timeout,
                    max_size=None,
                    # Observations are already JPEG-compressed; deflate only
                    # burns CPU on every predict.
                    compression=None,
                )
            except Exception as exc:
                last_exc = exc
                logger.error(
                    f"Handshake with {self.uri} failed within "
                    f"{self._open_timeout:.1f}s (attempt {attempt + 1}/2): "
                    f"{type(exc).__name__}: {exc}"
                )
                continue

            try:
                raw_metadata = await asyncio.wait_for(
                    self.websocket.recv(), timeout=self._open_timeout
                )
            except TimeoutError as exc:
                last_exc = exc
                logger.error(
                    f"Server sent no metadata within {self._open_timeout:.1f}s; "
                    f"aborting the dead connection (attempt {attempt + 1}/2)"
                )
                self._abort_websocket_transport(self.websocket)
                self.websocket = None
                continue

            self.metadata = msgpack.unpackb(raw_metadata)
            logger.info(f"Connected! Server metadata: {self.metadata}")
            return

        raise ConnectionError(
            f"Failed to connect to {self.uri} after 2 attempts"
        ) from last_exc

    @staticmethod
    def _abort_websocket_transport(ws) -> None:
        """Best-effort RST so a stuck recv or close handshake cannot block us."""
        abort = getattr(ws, "abort", None)
        if callable(abort):
            try:
                abort()
                return
            except Exception:
                pass

        for holder in (ws, getattr(ws, "writer", None)):
            transport = getattr(holder, "transport", None) if holder else None
            if transport is not None and hasattr(transport, "abort"):
                try:
                    transport.abort()
                    return
                except Exception:
                    pass

    async def predict(self, obs: Dict) -> Dict:
        """Get action prediction from observation.

        Args:
            obs: Observation dictionary containing:
                - 'image': Image array (H, W, C)
                - 'prompt': Optional text prompt
                - 'state': Optional robot state

        Returns:
            Dictionary with:
                - 'action': Predicted action array
                - 'server_timing': Timing information
        """
        if self.websocket is None:
            raise RuntimeError("Not connected. Call connect() first.")

        ziped = msgpack.packb(obs)
        size_bytes = len(ziped)
        print(f"{size_bytes / 1024:.2f} KB")
        print(f"{size_bytes / 1024 / 1024:.2f} MB")
        await self.websocket.send(ziped)
        response = msgpack.unpackb(await self.websocket.recv())
        return response

    async def close(self):
        """Close the connection by aborting the transport.

        A graceful close waits for the server's close frame, but the server's
        event loop is blocked while inference runs on the GPU, so that wait
        reliably times out. Worse, the server then sees a RST anyway; if its
        session cleanup only runs on the normal close path, a stale session keeps
        the model slot and the next connect hangs waiting for metadata. Sending
        the RST up front routes the server straight to its error cleanup.
        """
        ws = self.websocket
        if ws is None:
            return

        self.websocket = None
        self._abort_websocket_transport(ws)
        # Yield once so any pending recv() coroutine raises ConnectionClosed now.
        await asyncio.sleep(0)
        logger.info("Connection closed")

    async def reset(self):
        """Reset the policy (if supported)."""
        pass

    # ============ Synchronous methods (using independent thread event loop) ============

    def _start_background_loop(self):
        """Start event loop in background thread."""
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        self._loop.run_forever()

    def _ensure_loop(self):
        """Ensure background event loop is running."""
        if self._loop is None or not self._loop.is_running():
            self._thread = threading.Thread(
                target=self._start_background_loop, daemon=True
            )
            self._thread.start()
            # Wait for loop to start
            import time

            while self._loop is None:
                time.sleep(0.01)

    def _run_async(self, coro):
        """Run coroutine in background event loop."""
        self._ensure_loop()
        future = asyncio.run_coroutine_threadsafe(coro, self._loop)
        return future.result()

    def connect_sync(self):
        """Synchronously connect to server."""
        return self._run_async(self.connect())

    def predict_sync(self, obs: Dict) -> Dict:
        """Synchronous prediction method.

        Args:
            obs: Observation dictionary

        Returns:
            Prediction result dictionary
        """
        return self._run_async(self.predict(obs))

    def close_sync(self):
        """Synchronously close connection."""
        result = self._run_async(self.close())
        # Stop event loop
        if self._loop:
            self._loop.call_soon_threadsafe(self._loop.stop)
        return result
