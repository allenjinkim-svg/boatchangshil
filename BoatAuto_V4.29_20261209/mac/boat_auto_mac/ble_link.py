"""BLE UART link to BOAT_AUTO on its own asyncio thread (bleak). The Tk thread only
calls send()/close() and drains `inbox`; it never awaits Bluetooth."""
import asyncio
import queue
import threading
import time

from boat_protocol import packet

SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   # write (laptop -> board)
TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   # notify (board -> laptop)
HEARTBEAT_S = 0.2        # board stops after 700ms without AH
UI_ALIVE_S = 0.5         # no heartbeat if the window stopped updating
OUTBOX_MAX = 64           # queued commands (settings burst on connect is ~23 lines)
WRITE_TIMEOUT_S = 1.0     # macOS write-with-response ACKs can lag behind a notification burst
RECONNECT_DELAY_S = 1.0   # after an OS-reported disconnect, try the same board again


async def discover(timeout=5.0):
    from bleak import BleakScanner
    found = await BleakScanner.discover(timeout=timeout, service_uuids=[SERVICE_UUID], return_adv=True)
    result = []
    for device, adv in found.values():
        name = adv.local_name or device.name or "BOAT_AUTO?"
        result.append((name, device.address, adv.rssi))
    return sorted(result, key=lambda x: -(x[2] or -999))


def discover_sync(timeout=5.0):
    return asyncio.run(discover(timeout))


class BoatLink:
    """States: connecting -> connected -> closed. `inbox` gets (monotonic_time, bytes) and
    ("event", text) tuples. Heartbeats are generated here, but only while ui_alive is recent."""

    def __init__(self, address, client_factory=None):
        self.address = address
        self.inbox = queue.Queue()
        self.connected = False
        self.closed = False
        self.error = None
        self.ui_alive = time.monotonic()
        self.writes_ok = 0
        self.write_timeouts = 0
        self._fail_run = 0
        self.reconnects = 0
        self._client_factory = client_factory
        self._loop = None
        self._outbox = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._main, daemon=True)
        self._thread.start()

    # ---- called from the UI thread ----
    def send(self, line):
        data = packet(line)
        loop, outbox = self._loop, self._outbox
        if not self.connected or loop is None:
            return False
        loop.call_soon_threadsafe(self._enqueue, data)
        return True

    def close(self, timeout=1.0):
        """Send AE (best effort), then disconnect."""
        self._stop.set()
        self._thread.join(timeout)

    # ---- BLE thread ----
    def _enqueue(self, data):
        if data in (b"AE\n", b"E\n"):
            while not self._outbox.empty():     # stop overtakes anything queued
                self._outbox.get_nowait()
        # Mac 1.23 (12/09 16:53): room for the whole settings burst (20+ lines on connect). Before, only 8 fit and
        # the rest was dropped, so later settings (speed, trim, turn values...) never reached the board.
        if self._outbox.qsize() >= OUTBOX_MAX:
            self.inbox.put(("event", "명령 전송 지연 · 대기 명령 폐기"))
            return
        self._outbox.put_nowait((time.monotonic(), data))

    def _main(self):
        """Keeps the link up until the user closes it: every drop is followed by a reconnect.
        Reconnecting never starts the motors; the board stops them itself when the link drops."""
        try:
            while not self._stop.is_set():
                try:
                    asyncio.run(self._run())
                except Exception as exc:   # noqa: BLE001 - shown to the user
                    self.error = f"{type(exc).__name__}: {exc}".rstrip(": ")
                    self.inbox.put(("event", "연결 끊김 · 보드는 모터 정지 · 자동 재연결 중… (" + self.error + ")"))
                self.connected = False
                if self._stop.wait(RECONNECT_DELAY_S):
                    break
                self.reconnects += 1
                self.inbox.put(("event", f"재연결 시도 {self.reconnects}회째…"))
        finally:
            self.connected = False
            self.closed = True
            self.inbox.put(("event", "연결 종료"))

    def _notify(self, _char, data):
        self.inbox.put((time.monotonic(), bytes(data)))

    async def _write(self, client, data, response=True):
        """A slow ACK never drops the link; it is only counted. Safety does not depend on it:
        the board stops the motors by itself after 700ms without a heartbeat."""
        try:
            await asyncio.wait_for(client.write_gatt_char(RX_UUID, data, response=response), WRITE_TIMEOUT_S)
        except asyncio.TimeoutError:
            self.write_timeouts += 1
            self._fail_run += 1
            self.inbox.put(("event", f"쓰기 응답 지연 '{data.decode().strip()}' (연속 {self._fail_run}회, 누적 {self.write_timeouts}회) · 연결 유지"))
            return False
        self._fail_run = 0
        self.writes_ok += 1
        return True

    async def _run(self):
        self._loop = asyncio.get_running_loop()
        self._outbox = asyncio.Queue()
        factory = self._client_factory
        if factory is None:
            from bleak import BleakClient
            factory = BleakClient
        disconnected = asyncio.Event()
        async with factory(self.address, timeout=15.0,
                           disconnected_callback=lambda _c: disconnected.set()) as client:
            await client.start_notify(TX_UUID, self._notify)
            await self._write(client, b"AE\n")          # connect = motors neutral first
            self.connected = True
            self._fail_run = 0
            self.inbox.put(("event", "연결됨 · 모터 중립 명령 전송" + (" (재연결 · 출발은 다시 눌러야 함)" if self.reconnects else "")))
            next_hb = 0.0
            try:
                while not self._stop.is_set():
                    if disconnected.is_set() or not client.is_connected:
                        raise ConnectionError("macOS가 연결 끊김을 알림")
                    now = time.monotonic()
                    if now >= next_hb and now - self.ui_alive <= UI_ALIVE_S:
                        await self._write(client, b"AH\n", response=False)  # heartbeat: no ACK round trip
                        next_hb = now + HEARTBEAT_S
                    try:
                        queued_at, data = await asyncio.wait_for(self._outbox.get(), 0.02)
                    except asyncio.TimeoutError:
                        continue
                    # Only a stale joystick command is skipped (a newer one follows within 0.1s). Settings, starts and
                    # tests are always sent in order: dropping them after 0.2s lost "AK 360 ..." + "AT 360 1" (16:52).
                    if not data.startswith(b"J ") or time.monotonic() - queued_at <= 0.2:
                        await self._write(client, data)
                        self.inbox.put(("sent", data.decode().strip()))
            finally:
                self.connected = False
                if client.is_connected:
                    try:
                        await asyncio.wait_for(client.write_gatt_char(RX_UUID, b"AE\n", response=True), 0.3)
                    except Exception:   # noqa: BLE001
                        pass
