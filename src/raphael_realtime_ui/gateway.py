"""Read-only local browser gateway. Use a same-origin authenticated site proxy."""

import asyncio
from collections import deque
from contextlib import asynccontextmanager, suppress
import json
import logging
import os
from pathlib import Path
from time import time

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
from websockets.asyncio.client import connect
from websockets.exceptions import WebSocketException

from .telemetry import project, subscription_requests


LOGGER = logging.getLogger(__name__)
BRIDGE = os.getenv('RAPHAEL_ROSBRIDGE', 'ws://127.0.0.1:9090')
ORIGINS = set(os.getenv(
    'RAPHAEL_UI_ORIGINS', 'http://127.0.0.1:8000,http://localhost:8000').split(','))
DIST = Path(__file__).parent / 'frontend' / 'dist'


class Feed:
    def __init__(self):
        self.latest = {}
        self.findings = deque(maxlen=256)
        self.sequence = 0

    def put(self, kind, message):
        self.sequence += 1
        event = {'id': self.sequence, 'kind': kind, 'received_at': time(), 'message': message}
        if kind == 'finding':
            self.findings.append(event)
        else:
            self.latest[kind] = event

    def since(self, cursor):
        return sorted(
            (event for event in (*self.latest.values(), *self.findings) if event['id'] > cursor),
            key=lambda event: event['id'],
        )


async def ingest(feed):
    while True:
        try:
            async with connect(BRIDGE, max_size=8_000_000, max_queue=8,
                               open_timeout=5) as bridge:
                for request in subscription_requests():
                    await bridge.send(json.dumps(request))
                feed.put('connection', {'online': True})
                async for raw in bridge:
                    try:
                        packet = project(json.loads(raw))
                        if packet:
                            feed.put(*packet)
                    except (ValueError, TypeError):
                        continue
        except (OSError, TimeoutError, WebSocketException) as exc:
            LOGGER.warning('ROS bridge disconnected (%s)', type(exc).__name__)
        feed.put('connection', {'online': False})
        await asyncio.sleep(2)


@asynccontextmanager
async def lifespan(app):
    app.state.feed = Feed()
    task = asyncio.create_task(ingest(app.state.feed))
    try:
        yield
    finally:
        task.cancel()
        with suppress(asyncio.CancelledError):
            await task


app = FastAPI(lifespan=lifespan)


@app.websocket('/telemetry')
async def telemetry(socket: WebSocket):
    if socket.headers.get('origin') not in ORIGINS:
        await socket.close(code=1008)
        return
    await socket.accept()
    feed = socket.app.state.feed
    cursor = 0
    try:
        while True:
            batch = feed.since(cursor)
            if batch:
                await asyncio.wait_for(socket.send_json(batch), timeout=1.0)
                cursor = batch[-1]['id']
            await asyncio.sleep(0.1)
    except (TimeoutError, WebSocketDisconnect):
        return


if DIST.is_dir():
    app.mount('/', StaticFiles(directory=DIST, html=True), name='dashboard')
