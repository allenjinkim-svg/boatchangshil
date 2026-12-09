"""BOAT_AUTO V4.4 BLE line protocol, board model and CSV recording (no UI, no Bluetooth).

Firmware sends one ASCII line per notification (<=20 bytes, LF):
  V 4 | U state reason prepared | M left right | N heading10 centerMm | K span ready100
  F directionConfirmed frontTracked | G canal stop | B leftBase rightBase | D index mm seq
  Q p i d (PID terms, us; V4.1) | H kp ki kd (PID gains; V4.1) | C mode (V4.3: 1 both, 2 left, 3 right, 4 blind)
Commands: AH heartbeat, AC calibration, AS start, AE stop, G/B/W settings,
  P kp ki kd (gains, V4.1), T left right (1.5s propeller test, V4.1), J left right (manual joystick, V4.7;
  board returns to neutral/IDLE 400ms after the last J).
"""
import csv
import math
import os
import re
import time
from datetime import datetime

STATE_NAMES = ["대기", "방향 준비", "방향 준비 완료", "방향 정렬", "직선 주행", "도착",
               "모터 정지", "오류 정지", "출구 방향 확인", "프로펠러 시험", "수동 조종", "역회전 제동", "귀환(후진)", "회전 실험", "(없음)", "출발 방향 찾기(360°)"]
REASON_NAMES = ["", "사용자 정지", "Bluetooth 연결 끊김", "하트비트 미수신", "측면 거리 미수신",
                "정면 거리 미수신", "벽에 너무 가까움", "제한 시간 초과", "방향 준비 실패",
                "출발 조건 불충족 (기울기 12° 초과 또는 주행 중)", "도착 지점 감지", "센서 배치/수로 폭 확인", "출구 방향 판별 실패"]
SENSOR_NAMES = ["왼쪽 앞", "왼쪽 뒤", "오른쪽 앞", "오른쪽 뒤", "정면"]
SENSOR_KEYS = ["LF", "LR", "RF", "RR", "F"]
MODE_NAMES = ["—", "양쪽 벽 PID", "왼쪽 벽만", "오른쪽 벽만", "벽 못 봄 · 천천히 직진", "출발 직진(조향 없음)",
              "좌우 하나씩 · 위치 보정", "센서 하나 · 위치 보정",
              "—", "—", "—", "—", "—",   # 8-12: first wall (removed V4.24)
              "360° 돌며 정면 측정", "출발 방향으로 회전"]
NEUTRAL_STATES = {0, 2, 5, 6, 7}
ACTIVE_STATES = {3, 4, 8, 9, 10, 11, 12, 13, 15}
DEAD_US = 60             # default ESC deadband (V4.9); the board reports its live value in the S line
DISPLAY_STALE_S = 1.2
HOLD_MISSES = 3          # screen keeps the last valid value through this many no-echo packets

_PATTERNS = {
    "V": re.compile(r"V (\d+)"),
    "U": re.compile(r"U (\d{1,2}) (\d{1,2}) ([01])"),
    "M": re.compile(r"M (\d{4}) (\d{4})"),
    "N": re.compile(r"N (-?\d{1,5}) (-?\d{1,5})"),
    "K": re.compile(r"K (\d{1,4}) (\d{1,3})"),
    "F": re.compile(r"F ([01]) ([01])"),
    "G": re.compile(r"G (\d{1,4}) (\d{1,4})"),
    "B": re.compile(r"B (\d{1,4}) (\d{1,4})"),
    "D": re.compile(r"D ([0-4]) (-?\d{1,4}) (\d{1,5})(?: (\d{1,4}))?"),  # 4th: echo rise delay us (V4.12)
    "X": re.compile(r"X([A-Z]) (-?\d{1,7})(?: (-?\d{1,7}))?(?: (-?\d{1,7}))?(?: (-?\d{1,7}))?(?: (-?\d{1,7}))?"),  # timing (V4.12), turn (V4.18), 360 scan (V4.21)
    "Q": re.compile(r"Q (-?\d{1,5}) (-?\d{1,5}) (-?\d{1,5})"),
    "H": re.compile(r"H (\d{1,4}) (\d{1,4}) (\d{1,4})"),
    "C": re.compile(r"C (\d{1,2})"),
    "R": re.compile(r"R (-?\d{1,2}) (\d{1,6})(?: ([01]))?(?: (\d{1,4}))?"),
    "S": re.compile(r"S (\d{4}) (\d{4})(?: (\d{1,3}))?(?: ([01]))?"),
}


def packet(line):
    """Encode one command; firmware accepts <=20 bytes including LF."""
    data = (line.strip() + "\n").encode("ascii")
    if len(data) > 20:
        raise ValueError("BLE 명령은 20바이트 이하")
    return data


class LineSplitter:
    """Notifications normally carry one line, but never assume it."""
    def __init__(self):
        self._buffer = ""

    def feed(self, data):
        self._buffer += data.decode("ascii", errors="replace")
        lines = self._buffer.split("\n")
        self._buffer = lines.pop()[-200:]
        return [l.rstrip("\r") for l in lines if l.strip()]


class Sensor:
    def __init__(self):
        self.mm = -1          # last raw value (-1 = no echo / out of range)
        self.good_mm = -1     # last valid value
        self.at = None        # receive time of last packet
        self.good_at = None
        self.intervals = []   # recent receive intervals (s)
        self.count = 0
        self.misses = 0
        self.miss_run = 0     # consecutive no-echo packets since the last valid one
        self.rise_us = None   # V4.12: trigger -> Echo rise delay of the last packet (0 = Echo never rose)

    def update(self, mm, now):
        if self.at is not None:
            self.intervals = (self.intervals + [now - self.at])[-10:]
        self.at = now
        self.mm = mm
        self.count += 1
        if mm >= 20:
            self.good_mm, self.good_at = mm, now
            self.miss_run = 0
        else:
            self.misses += 1
            self.miss_run += 1

    def display(self, now):
        """Valid distance for display, None when missing or older than 1.2s."""
        if self.mm < 20 or self.at is None or now - self.at > DISPLAY_STALE_S:
            return None
        return self.mm

    def shown(self, now):
        """Screen value: (mm, held_misses). Keeps the last valid value through up to
        HOLD_MISSES no-echo packets (held_misses > 0 = held). None if nothing to show or
        no packet at all for 1.2s. Display only: recording and control never use this."""
        if self.at is None or now - self.at > DISPLAY_STALE_S or self.good_at is None:
            return None
        if self.mm >= 20:
            return self.mm, 0
        if self.miss_run <= HOLD_MISSES:
            return self.good_mm, self.miss_run
        return None

    def interval_ms(self):
        return None if not self.intervals else 1000 * sum(self.intervals) / len(self.intervals)


class BoardModel:
    def __init__(self):
        self.sensors = [Sensor() for _ in range(5)]
        self.version = None
        self.state = None
        self.reason = 0
        self.prepared = 0
        self.left_us = self.right_us = None
        self.heading10 = self.center_mm = None
        self.span = None
        self.direction = self.front_tracked = None
        self.canal = self.stop = None
        self.base_l = self.base_r = None
        self.pid = None   # (p, i, d)
        self.gains = None  # (kp, ki, kd)
        self.mode = None   # C line, V4.3
        self.speed = None  # (straight, max) us, S line V4.8
        self.dead = None   # deadband us, S line V4.9
        self.min_filter = None  # side min-of-two filter 0/1, S line V4.10
        self.trim = None   # (left trim %, start straight ms), R line V4.11
        self.sonar_grouped = None  # 1 = 3 groups, 0 = 5 singles (R line 3rd value, V4.13)
        self.brake_ms = None       # reverse-brake time at arrival (R line 4th value, V4.14)
        self.fallback = None       # one-sensor fallback modes 0/1 (XF line, V4.15)
        self.center_deg = None     # max lean toward the centre, deg (XF line 2nd value, V4.16)
        self.turn_us = None        # V4.18 turn strength (XU)
        self.turn_rev = None       # V4.25 reverse-side factor % (XU 2nd value)
        self.turns = {}            # V4.18 {45: (turn_ms, kick_ms), 90: ..., 180: ...} (XK)
        self.turn_angle = self.turn_dir = 0
        self.scan = {}             # V4.21 XY: start, dir, far_mm, min_deg
        self.scan_result = None    # V4.21 XS: (centre deg or -1, width deg, samples, plan deg clockwise)
        self.arrive = {}           # V4.29 XV: on, fwd_deg, max, count, decision (1 go on, 2 arrived)
        self.perf = {}     # V4.12 timing probe: ctl_work, ctl_gap, sonar_work, sonar_gap, tele_work, no_rise, no_echo (us / count per 1s)
        self.perf_at = None
        self.times = {}
        self.unknown = 0
        self.d_times = []

    def feed(self, line, now):
        """Returns the record kind ('D', 'U', ...) or None for unknown lines."""
        kind = line[:1]
        pattern = _PATTERNS.get(kind)
        m = pattern.fullmatch(line) if pattern else None
        if not m:
            self.unknown += 1
            return None
        if kind == "X":
            which, a, b, c = m.group(1), int(m.group(2)), m.group(3), m.group(4)
            if which == "V":
                vals = [int(x) for x in m.groups()[1:] if x is not None]
                if len(vals) != 5:
                    self.unknown += 1
                    return None
                self.arrive = dict(zip(("on", "fwd_deg", "max", "count", "decision"), vals))
                self.times["XV"] = now
                return "XV"
            if which == "T":
                vals = [int(x) for x in m.groups()[1:] if x is not None]
                if len(vals) != 3:
                    self.unknown += 1
                    return None
                self.scan.update(zip(("rt", "confirm", "stop_angle"), vals))   # V4.28: 3rd = where the spin stopped
                self.times["XT"] = now
                return "XT"
            if which == "Z":
                self.scan["skip_ms"] = a
                self.times["XZ"] = now
                return "XZ"
            if which in "YS":
                vals = [int(x) for x in m.groups()[1:] if x is not None]
                if len(vals) != 4:
                    self.unknown += 1
                    return None
                if which == "Y":
                    self.scan.update(zip(("start", "dir", "far_mm", "min_deg"), vals))
                else:
                    self.scan_result = tuple(vals)
                self.times["X" + which] = now
                return "X" + which
            if which not in "ABCFUK":
                self.unknown += 1
                return None
            if which == "U":
                self.turn_us = a
                self.turn_rev = int(b) if b is not None else None
                self.times["XU"] = now
                return "XU"
            if b is None:
                self.unknown += 1
                return None
            b = int(b)
            if which == "K":
                if c is None or a not in (15, 30, 45, 90, 180, 360):
                    self.unknown += 1
                    return None
                self.turns[a] = (b, int(c))
                self.times["XK"] = now
                return "XK"
            if which == "A":
                self.perf.update(ctl_work=a, ctl_gap=b)
            elif which == "B":
                self.perf.update(sonar_work=a, sonar_gap=b)
            elif which == "F":
                self.fallback = a
                self.center_deg = b
            else:
                self.perf.update(tele_work=a, no_rise=b, no_echo=int(c) if c else 0)
                self.perf_at = now
            self.times["X" + which] = now
            return "X" + which
        g = [int(x) for x in m.groups() if x is not None]
        self.times[kind] = now
        if kind == "V":
            self.version = g[0]
        elif kind == "U":
            self.state, self.reason, self.prepared = g
        elif kind == "M":
            self.left_us, self.right_us = g
        elif kind == "N":
            self.heading10, self.center_mm = (None, None) if g[0] == 32767 else g
        elif kind == "K":
            self.span = g[0]
        elif kind == "F":
            self.direction, self.front_tracked = g
        elif kind == "G":
            self.canal, self.stop = g
        elif kind == "B":
            self.base_l, self.base_r = g
        elif kind == "D":
            self.sensors[g[0]].update(g[1], now)
            self.sensors[g[0]].rise_us = g[3] if len(g) > 3 else None
            self.d_times = [t for t in self.d_times if now - t <= 2.0] + [now]
        elif kind == "Q":
            self.pid = tuple(g)
        elif kind == "H":
            self.gains = tuple(g)
        elif kind == "C":
            self.mode = g[0]
        elif kind == "R":
            self.trim = (g[0], g[1])
            self.sonar_grouped = g[2] if len(g) > 2 else None
            self.brake_ms = g[3] if len(g) > 3 else None
        elif kind == "S":
            self.speed = (g[0], g[1])
            if m.group(3):
                self.dead = g[2]
            if m.group(4):
                self.min_filter = g[3]
        return kind

    def fresh(self, kind, now, limit=1.0):
        t = self.times.get(kind)
        return t is not None and now - t <= limit

    def d_rate(self, now):
        recent = [t for t in self.d_times if now - t <= 2.0]
        return len(recent) / 2.0 if len(recent) > 1 else 0.0

    def state_text(self, now):
        if self.state is None or not self.fresh("U", now):
            return "주행 상태 미수신"
        name = STATE_NAMES[self.state] if self.state < len(STATE_NAMES) else f"상태 {self.state}"
        if self.reason:
            name += " · " + (REASON_NAMES[self.reason] if self.reason < len(REASON_NAMES) else f"사유 {self.reason}")
        return name

    def side_angle_deg(self, front, rear, base, now):
        a, b = self.sensors[front].shown(now), self.sensors[rear].shown(now)
        if a is None or b is None or not base:
            return None
        a, b = a[0], b[0]
        return math.degrees(math.atan2(a - b, base))


def unique_log_path(folder, prefix="boat", when=None):
    """logs/boat_20261207_141502.csv, with _2, _3 ... if that name exists."""
    os.makedirs(folder, exist_ok=True)
    stamp = (when or datetime.now()).strftime("%Y%m%d_%H%M%S")
    path = os.path.join(folder, f"{prefix}_{stamp}.csv")
    n = 2
    while os.path.exists(path):
        path = os.path.join(folder, f"{prefix}_{stamp}_{n}.csv")
        n += 1
    return path


class Recorder:
    """One CSV per connection: a row per distance packet with the board's latest status,
    plus event rows (button presses, connect/disconnect). Written by the UI thread only."""
    COLUMNS = ["time_s", "wall_clock", "event", "sensor", "mm", "seq",
               "LF", "LR", "RF", "RR", "F", "state", "reason", "prepared",
               "left_us", "right_us", "heading_deg", "center_mm", "p_us", "i_us", "d_us",
               "kp", "ki", "kd", "ctrl_mode", "front_tracked", "canal_mm", "stop_mm", "base_l", "base_r", "straight_us", "max_us", "dead_us",
               "rise_us", "ctl_work_us", "ctl_gap_us", "sonar_work_us", "sonar_gap_us", "tele_work_us", "no_rise_1s", "no_echo_1s"]

    def __init__(self, folder):
        self.path = unique_log_path(folder)
        self._file = open(self.path, "x", newline="", encoding="utf-8")
        self._csv = csv.writer(self._file)
        self._csv.writerow(self.COLUMNS)
        self._t0 = time.monotonic()
        self.rows = 0
        self._last_flush = self._t0

    PERF_KEYS = ["ctl_work", "ctl_gap", "sonar_work", "sonar_gap", "tele_work", "no_rise", "no_echo"]

    def _row(self, model, now, event="", sensor="", mm="", seq="", rise=""):
        p = model.pid or ("", "", "")
        k = model.gains or ("", "", "")
        heading = "" if model.heading10 is None else model.heading10 / 10
        latest = [s.mm if s.at is not None else "" for s in model.sensors]
        row = [f"{now - self._t0:.3f}", datetime.now().isoformat(timespec="milliseconds"), event, sensor, mm, seq,
               *latest, _v(model.state), _v(model.reason), _v(model.prepared),
               _v(model.left_us), _v(model.right_us), heading, _v(model.center_mm), *p, *k, _v(model.mode),
               _v(model.front_tracked), _v(model.canal), _v(model.stop), _v(model.base_l), _v(model.base_r),
               *(model.speed or ("", "")), _v(model.dead),
               rise, *(model.perf.get(k, "") for k in self.PERF_KEYS)]
        self._csv.writerow(row)
        self.rows += 1
        if now - self._last_flush >= 1.0:
            self._file.flush()
            self._last_flush = now

    def distance(self, model, line, now):
        parts = line.split()
        self._row(model, now, sensor=SENSOR_KEYS[int(parts[1])], mm=parts[2], seq=parts[3],
                  rise=parts[4] if len(parts) > 4 else "")

    def event(self, model, text, now=None):
        self._row(model, time.monotonic() if now is None else now, event=text)

    def close(self):
        if not self._file.closed:
            self._file.flush()
            self._file.close()


def _v(x):
    return "" if x is None else x
