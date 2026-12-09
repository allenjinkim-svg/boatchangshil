"""Host checks without Bluetooth hardware or Tk: protocol parsing, CSV recording,
unique file names, and the BLE thread's heartbeat gating / stop priority (fake bleak client)."""
import asyncio
import csv
import os
import sys
import tempfile
import time
from datetime import datetime

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import ble_link  # noqa: E402
from boat_protocol import BoardModel, LineSplitter, Recorder, packet, unique_log_path  # noqa: E402


def test_protocol():
    m, sp, t = BoardModel(), LineSplitter(), 100.0
    lines = sp.feed(b"V 4\nU 4 0 0\nM 1712 1688\nN -35 42\nQ -18 3 18\nH 430 150 300\nD 0 471 12\nD 4 -1 13\nD 2 4")
    assert lines[-1] == "D 4 -1 13" and sp.feed(b"69 14\n") == ["D 2 469 14"]
    for line in lines + ["D 2 469 14", "Z junk", "U 9 0 0", "N 32767 32767"]:
        m.feed(line, t)
    assert m.version == 4 and m.left_us == 1712 and m.pid == (-18, 3, 18) and m.gains == (430, 150, 300)
    assert m.sensors[0].display(t) == 471 and m.sensors[4].display(t) is None and m.sensors[2].display(t + 1.3) is None
    assert m.state == 9 and "프로펠러" in m.state_text(t) and m.heading10 is None and m.unknown == 1
    assert packet("P 430 150 300") == b"P 430 150 300\n"
    try:
        packet("P 3000 2000 2000 999999")
        raise AssertionError
    except ValueError:
        pass


def test_display_hold():
    m = BoardModel()
    m.feed("D 0 470 1", 0.0)
    for k in range(1, 4):
        m.feed(f"D 0 -1 {k + 1}", k * 0.33)
        assert m.sensors[0].shown(k * 0.33) == (470, k)
        assert m.sensors[0].display(k * 0.33) is None        # raw view still says missing
    m.feed("D 0 -1 9", 1.4)
    assert m.sensors[0].shown(1.4) is None                   # 4th miss -> blank
    m.feed("D 0 455 10", 1.7)
    assert m.sensors[0].shown(1.7) == (455, 0) and m.sensors[0].shown(3.0) is None


def test_recorder():
    with tempfile.TemporaryDirectory() as d:
        when = datetime(2026, 12, 7, 14, 15, 2)
        a, = [unique_log_path(d, when=when)]
        open(a, "w").close()
        b = unique_log_path(d, when=when)
        assert a.endswith("boat_20261207_141502.csv") and b.endswith("boat_20261207_141502_2.csv")
        r1, r2 = Recorder(d), Recorder(d)   # same second -> never overwrite
        assert r1.path != r2.path
        m = BoardModel()
        for line in ["U 4 0 0", "M 1700 1700", "N 12 -30", "Q 13 -2 -6", "H 430 150 300", "D 1 455 7"]:
            m.feed(line, 5.0)
        r1.event(m, "cmd AS", 5.0)
        r1.distance(m, "D 1 455 7", 5.0)
        r1.close()
        r2.close()
        rows = list(csv.DictReader(open(r1.path, encoding="utf-8")))
        assert rows[0]["event"] == "cmd AS" and rows[1]["sensor"] == "LR" and rows[1]["mm"] == "455"
        assert rows[1]["LR"] == "455" and rows[1]["heading_deg"] == "1.2" and rows[1]["p_us"] == "13" and rows[1]["kp"] == "430"


class FakeClient:
    instances = []
    hang_next = set()
    ack_delay = 0.0          # seconds per write-with-response (macOS ACKs take tens of ms)

    def __init__(self, address, timeout, disconnected_callback):
        self.writes, self.is_connected, self._cb, self._notify = [], False, disconnected_callback, None
        self.hang_on = set(FakeClient.hang_next)
        FakeClient.instances.append(self)

    async def __aenter__(self):
        self.is_connected = True
        return self

    async def __aexit__(self, *exc):
        self.is_connected = False

    async def start_notify(self, uuid, cb):
        assert uuid == ble_link.TX_UUID
        self._notify = cb

    async def write_gatt_char(self, uuid, data, response):
        assert uuid == ble_link.RX_UUID and len(data) <= 20
        assert response == (data != b"AH\n")          # heartbeat without ACK, commands with ACK
        if data in self.hang_on:
            self.hang_on.discard(data)
            await asyncio.sleep(5)
        if response and FakeClient.ack_delay:
            await asyncio.sleep(FakeClient.ack_delay)
        self.writes.append((time.monotonic(), data))
        if self._notify and data == b"AS\n":
            self._notify(None, bytearray(b"U 4 0 0\n"))


def wait(cond, limit=2.0):
    end = time.monotonic() + limit
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def test_link():
    FakeClient.instances.clear()
    link = ble_link.BoatLink("AA", client_factory=FakeClient)
    assert wait(lambda: link.connected)
    client = FakeClient.instances[0]
    assert client.writes[0][1] == b"AE\n"          # neutral first
    t0 = time.monotonic()
    while time.monotonic() - t0 < 0.7:              # UI alive -> heartbeats every ~200ms
        link.ui_alive = time.monotonic()
        time.sleep(0.02)
    hb = [w for w in client.writes if w[1] == b"AH\n"]
    assert 3 <= len(hb) <= 5, len(hb)
    assert link.send("AS") and wait(lambda: any(w[1] == b"AS\n" for w in client.writes))
    got = []
    assert wait(lambda: (got.extend(iter_inbox(link)) or any(x[1] == b"U 4 0 0\n" for x in got if x[0] != "event")))
    # Frozen UI -> heartbeats stop, so the board's 700ms watchdog stops the motors.
    n = len([w for w in client.writes if w[1] == b"AH\n"])
    time.sleep(1.0)
    assert len([w for w in client.writes if w[1] == b"AH\n"]) <= n + 2
    link.close()
    assert wait(lambda: link.closed)
    assert client.writes[-1][1] == b"AE\n"         # stop on close
    # One slow ACK (the 15:29 TimeoutError) must not drop the link.
    FakeClient.hang_next = {b"AS\n"}
    link = ble_link.BoatLink("BB", client_factory=FakeClient)
    assert wait(lambda: link.connected)
    assert link.send("AS")
    assert wait(lambda: link.write_timeouts == 1, 3.0)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 0.5:
        link.ui_alive = time.monotonic()
        time.sleep(0.02)
    assert link.connected and not link.closed and link._fail_run == 0
    # Three slow ACKs in a row still keep the link (only counted).
    FakeClient.hang_next = set()
    client = FakeClient.instances[-1]
    client.hang_on = {b"G 1180 400\n", b"B 100 100\n", b"W 240\n"}
    for k, line in enumerate(("G 1180 400", "B 100 100", "W 240"), start=2):
        assert link.send(line)
        assert wait(lambda: link.write_timeouts == k, 3.0)
    assert link.connected and link._fail_run >= 3
    # OS-reported drop -> automatic reconnect to the same board, neutral first, no AS resent.
    n = len(FakeClient.instances)
    client.is_connected = False
    assert wait(lambda: len(FakeClient.instances) > n and link.connected, 4.0)
    again = FakeClient.instances[-1]
    assert link.reconnects >= 1 and again.writes[0][1] == b"AE\n"
    assert not any(w[1] == b"AS\n" for w in again.writes)
    link.close()
    assert wait(lambda: link.closed)
    # Mac 1.23: a 25-line burst with slow ACKs (40ms each, ~1s total) arrives complete and in order;
    # only stale joystick lines may be skipped (the 16:52 "360 does not turn" bug).
    FakeClient.ack_delay = 0.04
    link = ble_link.BoatLink("CC", client_factory=FakeClient)
    assert wait(lambda: link.connected)
    client = FakeClient.instances[-1]
    burst = [f"AK 360 {14000 + k} 900" for k in range(23)] + ["AT 360 1", "J 1600 1600"]
    for line in burst:
        assert link.send(line)
    def sent():
        return [w[1].decode().strip() for w in client.writes if w[1] not in (b"AH\n", b"AE\n")]
    assert wait(lambda: "AT 360 1" in sent(), 4.0), sent()
    time.sleep(0.2)
    got = sent()
    assert got[:24] == burst[:24], got                   # every setting + the test command, in order
    assert "J 1600 1600" not in got                      # queued ~1s behind: skipped as stale
    FakeClient.ack_delay = 0.0
    link.close()
    assert wait(lambda: link.closed)


def iter_inbox(link):
    out = []
    while not link.inbox.empty():
        out.append(link.inbox.get_nowait())
    return out


def test_analyzer():
    import math as _m
    import analyze_run
    with tempfile.TemporaryDirectory() as d:
        r, m = Recorder(d), BoardModel()
        for line in ["U 0 0 0", "H 150 80 150", "G 1180 400", "B 100 100"]:
            m.feed(line, 0.0)
        r.event(m, "cmd AS", 1.0)
        m.feed("U 4 0 0", 1.0)
        r.event(m, "status U 4 0 0", 1.0)
        t, seq = 1.0, 0
        for k in range(150):                       # 9.75s of oscillating cruise
            t += 0.065
            m.feed(f"N {int(80 * _m.sin(t * 2))} {int(60 * _m.sin(t * 2 - 1))}", t)
            m.feed("M 1690 1710", t)
            m.feed("C 1" if k < 100 else "C 4", t)
            m.feed(f"Q 3 {min(30, k // 5)} -5", t)
            ch = k % 5
            mm = -1 if (ch == 1 and k % 3 == 0) else (3000 - k * 17 if ch == 4 else 470)
            line = f"D {ch} {mm} {seq}"
            seq += 1
            m.feed(line, t)
            r.distance(m, line, t)
        m.feed("U 5 10 0", t)
        r.event(m, "status U 5 10 0", t)
        r.close()
        runs = analyze_run.split_runs(analyze_run.load(r.path))
        assert len(runs) == 1 and runs[0]["end_state"] == 5
        s, _ = analyze_run.summarize(runs[0])
        assert 9 < s["duration"] < 11 and s["flips"] >= 4 and abs(s["max_heading"] - 8) < 0.2
        assert abs(s["mean_diff"] + 20) < 1e-6 and s["gains"] == ("150", "80", "150") and s["miss"]["LR"] > 0.2
        assert abs(s["modes"]["양쪽 벽 PID"] - 100 / 150) < 0.02, s["modes"]
        tips = analyze_run.advice(s)
        assert any("진동" in x for x in tips) and any("LR" in x for x in tips) and any("직진" in x for x in tips)
        assert analyze_run.main([r.path]) == 0


def test_timing_probe():
    import analyze_run
    with tempfile.TemporaryDirectory() as d:
        r, m = Recorder(d), BoardModel()
        t, seq = 0.0, 0
        for state, norise_every, gap in (("10", 3, 70000), ("4", 2, 99999)):
            m.feed(f"U {state} 0 0", t)
            for k in range(60):
                t += 0.065
                ch = k % 5
                miss = ch < 4 and k % norise_every == 0
                rise = 0 if miss and k % 4 == 0 else 450
                line = f"D {ch} {-1 if miss else 1300} {seq} {rise}"
                seq += 1
                assert m.feed(line, t) == "D" and m.sensors[ch].rise_us == rise
                r.distance(m, line, t)
                if k % 15 == 14:
                    for x in (f"XA 85 {20000 + k}", f"XB 26100 {gap}", "XC 1200 2 5"):
                        assert m.feed(x, t) == x[:2]
                    r.event(m, "perf", t)
        r.close()
        rows = analyze_run.load(r.path)
        assert rows[-1]["ctl_work_us"] == "85" and rows[-1]["sonar_gap_us"] == "99999" and rows[-1]["no_echo_1s"] == "5"
        report = analyze_run.timing_report(rows)
        manual = next(x for x in report if x.strip().startswith("수동"))
        auto = next(x for x in report if x.strip().startswith("자율"))
        assert "70/70" in manual and "100/100" in auto, (manual, auto)
        assert analyze_run.main([r.path]) == 0


if __name__ == "__main__":
    test_protocol()
    test_display_hold()
    test_recorder()
    test_link()
    test_analyzer()
    test_timing_probe()
    print("PASS: Mac host checks (protocol, 3-miss display hold, CSV/unique names, heartbeat gating, neutral on connect/close, slow-ACK tolerance, auto-reconnect, run analyzer, V4.12 timing probe by mode); no Tk/BLE hardware")
