"""모형선 자율주행 (Mac) — BOAT_AUTO V4.19 BLE 조종·센서 표시·주행 기록.

Space/Esc = 모터 정지. 창을 닫거나 연결이 끊기면 보드는 중립으로 멈춘다.
"""
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

from boat_protocol import (BoardModel, LineSplitter, Recorder, NEUTRAL_STATES, SENSOR_NAMES, MODE_NAMES, DEAD_US,
                           REASON_NAMES, STATE_NAMES)
import ble_link
import settings_file
import scan_view

APP_VERSION = "Mac 1.33"
LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
SETTINGS_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "settings.txt")
BG, PANEL, TEXT, MUTED, ACCENT, WARN, RED, GOOD = ("#11161c", "#1d2630", "#e8eef4", "#8b9aa8",
                                                    "#4fc3f7", "#ffc36a", "#ff6c7a", "#7ddc8c")
ACTION_WAIT_S = 1.5
VIEW_MAX_MM = 1500        # side-bar scale fixed at 150cm (user 17:50)
JOY_PERIOD_S = 0.1        # J command rate while the stick is held (board times out at 0.4s)
JOY_KEYS = {"Up": (0, 1), "Down": (0, -1), "Left": (-1, 0), "Right": (1, 0)}
# V4.18 joystick = phone app formula (user 15:19): 8 directions x 3 strength steps.
JOY_RANGE_US = 400          # 1900 - 1500
JOY_DEAD_US = 70            # |offset| <= 70 -> 1500, above it starts at 70
JOY_STEPS = ((0.40, 70), (0.70, 85), (9.9, 100))   # stick radius -> strength %
JOY_DIR_NAMES = {(0, 1): "전진", (1, 1): "전진+우", (1, 0): "제자리 우회전", (1, -1): "후진+우",
                 (0, -1): "후진", (-1, -1): "후진+좌", (-1, 0): "제자리 좌회전", (-1, 1): "전진+좌"}


def joy_direction(x, y):
    """Snap a stick vector to one of 8 directions (sx, sy in -1/0/1); None inside the 0.10 neutral circle."""
    import math
    if math.hypot(x, y) <= 0.10:
        return None
    k = round(math.atan2(y, x) / (math.pi / 4)) % 8
    return round(math.cos(k * math.pi / 4)), round(math.sin(k * math.pi / 4))


def joy_strength(x, y):
    import math
    r = math.hypot(x, y)
    return next(pct for limit, pct in JOY_STEPS if r <= limit)


def joy_pwm_for(direction, pct):
    """Phone formula: forward 625, turn 375 (per mille), range 400us, both sides scaled together past 400,
    then each motor: |offset| <= 70 -> 1500, else 1500 + sign * (70 + (|offset| - 70) * pct/100)."""
    if direction is None or pct <= 0:
        return 1500, 1500
    sx, sy = direction
    fwd, turn = 625 * sy, 375 * sx
    left, right = JOY_RANGE_US * (fwd + turn) / 1000, JOY_RANGE_US * (fwd - turn) / 1000
    big = max(abs(left), abs(right))
    if big > JOY_RANGE_US:
        left, right = left * JOY_RANGE_US / big, right * JOY_RANGE_US / big

    def us(v):
        if abs(v) <= JOY_DEAD_US:
            return 1500
        return int(round(1500 + (1 if v > 0 else -1) * (JOY_DEAD_US + (abs(v) - JOY_DEAD_US) * pct / 100)))
    return us(left), us(right)
TICK_MS = 50
TURN_ANGLES = (15, 30, 45, 90, 180, 360)
TURN_HOW = {a: "양쪽 반대로" for a in TURN_ANGLES}
DEFAULTS = settings_file.defaults()


class App:
    def __init__(self, root):
        self.root = root
        self.model = BoardModel()
        self.splitter = LineSplitter()
        self.link = None
        self.recorder = None
        self.devices = []
        self.pending = None          # (command, sent_at, state_before)
        self.feedback = ""
        self.feedback_at = 0.0
        self._last_u = None
        self.history = []            # (t, heading_deg, center_cm) for the strip chart
        self.joy = (0.0, 0.0)        # (turn, throttle) in -1..1 from the pad
        self.joy_keys = set()
        self.key_pct = 70                # arrow-key strength, keys 1/2/3 = 70/85/100%
        self.joy_active = False
        self.joy_sent_at = 0.0
        self.settings_sent_for = None   # (link id, reconnect count) already configured
        self.trace = scan_view.ScanTrace()   # Mac 1.29: 360° start measurement picture
        self.scan_win = None
        root.title("모형선 자율주행 · " + APP_VERSION)
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        for key in ("<space>", "<Escape>"):
            root.bind(key, lambda _e: self.stop_motors())
        for name in JOY_KEYS:
            root.bind(f"<KeyPress-{name}>", lambda _e, n=name: self.joy_key(n, True))
            root.bind(f"<KeyRelease-{name}>", lambda _e, n=name: self.joy_key(n, False))
        for key, pct in (("1", 70), ("2", 85), ("3", 100)):
            root.bind(f"<KeyPress-{key}>", lambda _e, p=pct: self.set_key_pct(p))
        self._style()
        self._build()
        self.load_settings(initial=True)
        self.tick()

    # ------------------------------------------------------------------ UI
    def _style(self):
        s = ttk.Style()
        s.theme_use("clam")
        s.configure(".", background=BG, foreground=TEXT, fieldbackground=PANEL)
        s.configure("TFrame", background=BG)
        s.configure("Panel.TFrame", background=PANEL)
        s.configure("TLabel", background=BG, foreground=TEXT, font=("Apple SD Gothic Neo", 13))
        s.configure("Muted.TLabel", foreground=MUTED, font=("Apple SD Gothic Neo", 11))
        s.configure("Big.TLabel", foreground=ACCENT, font=("Apple SD Gothic Neo", 20, "bold"))
        s.configure("Warn.TLabel", foreground=WARN, font=("Apple SD Gothic Neo", 12))
        s.configure("TButton", background=PANEL, foreground=ACCENT, font=("Apple SD Gothic Neo", 13), padding=6)
        s.map("TButton", background=[("active", "#2a3744"), ("disabled", BG)], foreground=[("disabled", "#4b5866")])
        s.configure("Stop.TButton", foreground=RED, font=("Apple SD Gothic Neo", 14, "bold"))
        s.configure("TLabelframe", background=BG, foreground=MUTED)
        s.configure("TLabelframe.Label", background=BG, foreground=MUTED)
        s.configure("TEntry", fieldbackground=PANEL, foreground=TEXT, insertcolor=TEXT)

    def _build(self):
        top = ttk.Frame(self.root, padding=10)
        top.pack(fill="x")
        ttk.Label(top, text="모형선 자율주행", font=("Apple SD Gothic Neo", 20, "bold")).pack(side="left")
        self.connect_btn = ttk.Button(top, text="연결", command=self.toggle_connect)
        self.connect_btn.pack(side="right")
        self.device_box = ttk.Combobox(top, state="readonly", width=34)
        self.device_box.pack(side="right", padx=6)
        self.scan_btn = ttk.Button(top, text="BOAT_AUTO 검색", command=self.scan)
        self.scan_btn.pack(side="right")

        body = ttk.Frame(self.root, padding=(10, 0, 10, 10))
        body.pack(fill="both", expand=True)
        left = ttk.Frame(body)
        left.pack(side="left", fill="y")
        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True, padx=(12, 0))
        extra = ttk.Frame(body, width=330)      # V4.18: third column (turn test), the window is wide enough
        extra.pack(side="left", fill="y", padx=(12, 0))
        self.vars = {}
        self._build_turn(extra)      # right column: turn test, 360 start, log (joystick in the middle column)
        self._build_scan(extra)

        # Sensor picture, same layout as the phone app.
        self.canvas = tk.Canvas(left, width=360, height=400, bg=BG, highlightthickness=0)
        self.canvas.pack()
        self.chart = tk.Canvas(left, width=360, height=150, bg=PANEL, highlightthickness=0)
        self.chart.pack(pady=(6, 0))
        ttk.Label(left, text="최근 20초 · 파랑 진행각(°) · 노랑 중앙편차(cm)", style="Muted.TLabel").pack()

        self.status = ttk.Label(right, text="보드 전원을 켜고 BOAT_AUTO를 검색하세요.", style="Muted.TLabel", wraplength=480)
        self.status.pack(anchor="w")
        self.conn_info = ttk.Label(right, text="", style="Muted.TLabel", wraplength=480)
        self.conn_info.pack(anchor="w")
        self.stage = ttk.Label(right, text="상태 미수신", style="Big.TLabel")
        self.stage.pack(anchor="w", pady=(6, 0))
        self.motors = ttk.Label(right, text="명령 PWM: 왼 — / 오 —")
        self.motors.pack(anchor="w")
        self.nav = ttk.Label(right, text="진행 각도 — / 중앙 편차 —")
        self.nav.pack(anchor="w")
        self.pid_info = ttk.Label(right, text="PID: —", style="Muted.TLabel", wraplength=480)
        self.pid_info.pack(anchor="w")
        self.front_info = ttk.Label(right, text="", style="Warn.TLabel", wraplength=480)
        self.front_info.pack(anchor="w")
        self.timing = ttk.Label(right, text="", style="Muted.TLabel", wraplength=480)
        self.timing.pack(anchor="w")
        self.perf_label = ttk.Label(right, text="", style="Muted.TLabel", wraplength=480)
        self.perf_label.pack(anchor="w")

        actions = ttk.Frame(right)
        actions.pack(fill="x", pady=(10, 0))
        self.start_btn = ttk.Button(actions, text="출발", command=lambda: self.action("AS"))
        self.return_btn = ttk.Button(actions, text="귀환(후진)", command=lambda: self.action("AR"))
        self.stop_btn = ttk.Button(actions, text="모터 정지 (Space)", style="Stop.TButton", command=self.stop_motors)
        for b in (self.start_btn, self.return_btn, self.stop_btn):
            b.pack(side="left", expand=True, fill="x", padx=2)
        self.feedback_label = ttk.Label(right, text="", style="Warn.TLabel", wraplength=480)
        self.feedback_label.pack(anchor="w", pady=(4, 0))


        cfg = ttk.Labelframe(right, text="설정 (모터 중립일 때만 적용)", padding=8)
        cfg.pack(fill="x", pady=(10, 0))
        fields = [("수로 폭 cm", "canal"), ("정지 거리 cm", "stop"), ("앞뒤 간격 왼 cm", "base_l"),
                  ("앞뒤 간격 오 cm", "base_r"), ("좌우 센서 폭 cm", "span")]
        grid = ttk.Frame(cfg)
        grid.pack(fill="x")
        for i, (label, key) in enumerate(fields):
            default = DEFAULTS[key]
            ttk.Label(grid, text=label, style="Muted.TLabel").grid(row=i // 3, column=(i % 3) * 2, sticky="e", padx=(6, 2))
            self.vars[key] = tk.StringVar(value=default)
            ttk.Entry(grid, textvariable=self.vars[key], width=7).grid(row=i // 3, column=(i % 3) * 2 + 1, pady=2)
        ttk.Button(grid, text="치수 적용", command=self.apply_geometry).grid(row=1, column=5, sticky="w", padx=6)
        rows = []
        for i in range(4):   # V4.18: 4 fields per row so three columns fit a MacBook screen
            r = ttk.Frame(cfg)
            r.pack(fill="x", pady=(8 if i == 0 else 4, 0))
            rows.append(r)
        pid_row2 = rows[3]
        for row, items in ((rows[0], [("Kp µs/m", "kp"), ("Ki µs/(m·s)", "ki"), ("Kd µs/rad", "kd"), ("데드존 µs", "dead")]),
                           (rows[1], [("직진 µs", "straight"), ("상한 µs", "max"), ("왼쪽 보정 %", "trim"), ("중앙각 °", "cdeg")]),
                           (rows[2], [("출발 직진 ms", "straight_ms"), ("역회전 ms", "brake"), ("작은값 0/1", "minf"), ("동시측정 0/1", "sgroup")]),
                           (rows[3], [("한센서 보정 0/1", "fb")])):
            for label, key in items:
                default = DEFAULTS[key]
                ttk.Label(row, text=label, style="Muted.TLabel").pack(side="left", padx=(6, 2))
                self.vars[key] = tk.StringVar(value=default)
                ttk.Entry(row, textvariable=self.vars[key], width=6).pack(side="left")
        ttk.Button(pid_row2, text="PID·속도 적용", command=self.apply_pid).pack(side="left", padx=8)
        file_row = ttk.Frame(cfg)
        file_row.pack(fill="x", pady=(8, 0))
        ttk.Button(file_row, text="설정 파일 열기(메모장)", command=self.open_settings).pack(side="left", padx=2)
        ttk.Button(file_row, text="설정 파일 읽기·전송", command=lambda: self.load_settings(send=True)).pack(side="left", padx=2)
        ttk.Label(file_row, text="settings.txt · 연결되면 자동 전송\n적용하면 파일에 저장", style="Muted.TLabel").pack(side="left", padx=6)
        joy = ttk.Labelframe(right, text="수동 조종 · 8방향 × 3단계 · 떼면 중립 · Space 정지", padding=8)
        joy.pack(fill="x", pady=(10, 0))
        self.pad = tk.Canvas(joy, width=170, height=170, bg=PANEL, highlightthickness=0)
        self.pad.pack(side="left")
        self.pad.bind("<ButtonPress-1>", self.pad_drag)
        self.pad.bind("<B1-Motion>", self.pad_drag)
        self.pad.bind("<ButtonRelease-1>", lambda _e: self.pad_release())
        side = ttk.Frame(joy)
        side.pack(side="left", fill="both", expand=True, padx=12)
        self.joy_label = ttk.Label(side, text="중립 · 왼 1500 / 오 1500 µs", style="Muted.TLabel")
        self.joy_label.pack(anchor="w")
        self.key_label = ttk.Label(side, text="방향키 세기: 70% (1/2/3 키 = 70/85/100%)", style="Muted.TLabel", wraplength=300)
        self.key_label.pack(anchor="w", pady=(4, 0))
        ttk.Label(side, text="패드: 안쪽 원 = 중립, 링 3개 = 70 / 85 / 100%\n"
                             "방향은 8방향(45° 단위)으로 고정\n"
                             "100%: 전진 1750 · 대각 1900/1600\n"
                             "제자리 1650/1350 · 주행 중에는 안 됨", style="Muted.TLabel", justify="left").pack(anchor="w", pady=(4, 0))

        self.log_label = ttk.Label(extra, text="기록: 연결하면 logs 폴더에 새 CSV를 만듭니다.", style="Muted.TLabel", wraplength=300)
        self.log_label.pack(anchor="w", pady=(8, 0))
        ttk.Button(extra, text="기록 폴더 열기", command=self.open_logs).pack(anchor="w")

    def _build_turn(self, parent):
        """V4.18 turn test: values per angle, apply, 6 test buttons (same sequence the 360 scan start uses)."""
        box = ttk.Labelframe(parent, text="회전 실험 · 회전 → 0.1초 중립 → 반대로 쳐서 정지", padding=8)
        box.pack(fill="x")
        ttk.Label(box, text="벽선에 맞춰 놓고 버튼 → 실제 각도 확인 → 값 고치고 적용 (뱃머리 25cm 이상 띄우기)",
                  style="Muted.TLabel", wraplength=300).pack(anchor="w")
        top = ttk.Frame(box)
        top.pack(fill="x", pady=(8, 2))
        ttk.Label(top, text="회전 세기 ±µs", style="Muted.TLabel").pack(side="left")
        self.vars["turn_us"] = tk.StringVar(value=DEFAULTS["turn_us"])
        ttk.Entry(top, textvariable=self.vars["turn_us"], width=6).pack(side="left", padx=4)
        ttk.Label(top, text="후진 계수 %", style="Muted.TLabel").pack(side="left", padx=(10, 0))
        self.vars["turn_rev"] = tk.StringVar(value=DEFAULTS["turn_rev"])
        ttk.Entry(top, textvariable=self.vars["turn_rev"], width=5).pack(side="left", padx=4)
        grid = ttk.Frame(box)
        grid.pack(fill="x", pady=(4, 0))
        for c, head in enumerate(("", "회전 ms", "쳐주기 ms", "", "")):
            ttk.Label(grid, text=head, style="Muted.TLabel").grid(row=0, column=c, padx=2)
        self.turn_buttons = []
        for r, angle in enumerate(TURN_ANGLES, 1):
            ttk.Label(grid, text=f"{angle}°").grid(row=r, column=0, sticky="e", padx=(0, 4))
            for c, key in ((1, f"turn{angle}"), (2, f"kick{angle}")):
                self.vars[key] = tk.StringVar(value=DEFAULTS[key])
                ttk.Entry(grid, textvariable=self.vars[key], width=6).grid(row=r, column=c, padx=2, pady=2)
            for c, (label, d) in ((3, ("시계 ↻", 1)), (4, ("반시계 ↺", -1))):
                b = ttk.Button(grid, text=label, width=7, command=lambda a=angle, d=d: self.turn_test(a, d))
                b.grid(row=r, column=c, padx=2)
                self.turn_buttons.append(b)
        ttk.Label(box, text="모든 각도 = 양쪽 반대로 제자리 회전 · 쳐주기 0 = 안 침\n회전·쳐주기 ms 제한 없음 (0 이상)",
                  style="Muted.TLabel").pack(anchor="w", pady=(4, 0))
        ttk.Button(box, text="회전값 적용", command=self.apply_turn).pack(anchor="w", pady=(6, 0))
        self.turn_last = ttk.Label(box, text="마지막 실험: —", style="Warn.TLabel", wraplength=300)
        self.turn_last.pack(anchor="w", pady=(6, 0))
        self.turn_board = ttk.Label(box, text="보드 회전값: 미수신 (V4.18 펌웨어 필요)", style="Muted.TLabel", wraplength=300)
        self.turn_board.pack(anchor="w")

    SCAN_FIELDS = (("360출발 0/1", "scan_start"), ("실시간 0/1", "scan_rt"), ("연속막힘 회", "scan_confirm"),
                   ("스캔방향 ±1", "scan_dir"), ("트임 cm", "scan_far"), ("최소폭 °", "scan_min"), ("제외 ms", "scan_skip"),
                   ("도착확인 0/1", "arr_scan"), ("앞범위 ±°", "arr_fwd"), ("도착확인 최대", "arr_max"))

    def _build_scan(self, parent):
        """360 scan start settings (V4.21). Details: settings.txt comments."""
        box = ttk.Labelframe(parent, text="출발(360°) · 자세한 설명은 settings.txt", padding=6)
        box.pack(fill="x", pady=(8, 0))
        grid = ttk.Frame(box)
        grid.pack(fill="x")
        for i, (label, key) in enumerate(self.SCAN_FIELDS):
            r, c = divmod(i, 2)
            ttk.Label(grid, text=label, style="Muted.TLabel").grid(row=r, column=c * 2, sticky="e", padx=(4, 2))
            self.vars[key] = tk.StringVar(value=DEFAULTS[key])
            ttk.Entry(grid, textvariable=self.vars[key], width=6).grid(row=r, column=c * 2 + 1, pady=1)
        ttk.Button(box, text="출발 값 적용", command=self.apply_scan).pack(anchor="w", pady=(4, 0))
        self.scan_label = ttk.Label(box, text="360° 결과: —", style="Warn.TLabel", wraplength=300)
        self.scan_label.pack(anchor="w", pady=(4, 0))
        ttk.Button(box, text="360° 측정 보기 · 다시 보기", command=self.show_scan).pack(anchor="w", pady=(4, 0))

    def scan_lines(self):
        try:
            sc = {k: int(float(self.vars[k].get().replace(",", "."))) for _, k in self.SCAN_FIELDS}
        except ValueError:
            return None, "360° 출발 값은 숫자로 입력하세요."
        for ok, text in [(sc["scan_start"] in (0, 1), "360출발 0 또는 1"), (sc["scan_dir"] in (1, -1), "스캔방향 1 또는 -1"),
                         (30 <= sc["scan_far"] <= 400, "트임 30~400cm"), (10 <= sc["scan_min"] <= 300, "최소폭 10~300°"),
                         (0 <= sc["scan_skip"] <= 5000, "제외 0~5000ms"), (sc["scan_rt"] in (0, 1), "실시간 0 또는 1"),
                         (1 <= sc["scan_confirm"] <= 20, "연속막힘 1~20회"), (sc["arr_scan"] in (0, 1), "도착확인 0 또는 1"),
                         (10 <= sc["arr_fwd"] <= 180, "앞범위 10~180°"), (0 <= sc["arr_max"] <= 10, "도착확인 최대 0~10")]:
            if not ok:
                return None, "출발: " + text
        return [f"AY {sc['scan_start']} {sc['scan_dir']} {sc['scan_rt']}", f"AX {sc['scan_confirm']}", f"AZ {sc['scan_far'] * 10} {sc['scan_min']} {sc['scan_skip']}",
                f"AV {sc['arr_scan']} {sc['arr_fwd']} {sc['arr_max']}"], None

    SCAN_COLORS = {"BG": BG, "GRID": "#34424f", "MUTED": MUTED, "TEXT": TEXT, "ACCENT": ACCENT,
                   "OPEN": GOOD, "OPEN_BG": "#1f3a2a", "WALL": WARN, "TARGET": RED}

    def open_scan_window(self):
        if self.scan_win is None or self.scan_win.closed:
            self.scan_win = scan_view.ScanView(tk, self.root, self.trace, self.SCAN_COLORS)

    def show_scan(self):
        """Button: open the picture; replay the last measurement if there is one."""
        self.open_scan_window()
        if self.trace.samples and not self.trace.active:
            self.scan_win.replay(time.monotonic())
        elif not self.trace.samples:
            self.set_feedback("아직 360° 측정이 없어요 · 출발(360출발 1)을 누르면 회전하며 그려집니다.")

    def scan_feed(self, kind, line, t):
        """Collects the front readings of the board's 360° spin (state 15, mode 13) and its result (XS)."""
        m, tr = self.model, self.trace
        spinning = m.state == 15 and m.mode == 13 and m.fresh("C", t, 0.6)
        if kind in ("U", "C"):
            if spinning and not tr.active and not getattr(self, "_scan_running", False):
                sc = m.scan or {}
                turn = (m.turns.get(360) or (16500, 0))[0]
                tr.start(t, turn, sc.get("dir", 1), sc.get("far_mm", 2500), sc.get("min_deg", 40), sc.get("skip_ms", 200))
                self._scan_running = True
                tr.arrival = getattr(self, "_before_scan", None) == 11      # V4.29: spin right after the arrival brake
                tr.fwd_deg = (m.arrive or {}).get("fwd_deg", 120)
                self.open_scan_window()
                if self.recorder:
                    self.recorder.event(m, f"scan start turn360 {turn}ms dir {tr.dir}", t)
            elif tr.active and not spinning:
                tr.stop(t)
            if m.state != 15:
                self._scan_running = False
                if kind == "U":
                    self._before_scan = m.state
        elif kind == "D" and tr.active:
            parts = line.split()
            if parts[1] == "4":
                tr.add(t, int(parts[2]))
        elif kind == "XS" and not tr.active and tr.done_at is not None and t > tr.done_at and m.scan_result and m.scan_result[2]:
            tr.result = m.scan_result
            tr.stop_a = (m.scan or {}).get("stop_angle", 0) or 0

    def apply_scan(self):
        self.apply(self.scan_lines, "출발 값 전송")

    def turn_lines(self):
        try:
            u = int(float(self.vars["turn_us"].get()))
            rev = int(float(self.vars["turn_rev"].get()))
            vals = {a: (int(float(self.vars[f"turn{a}"].get())), int(float(self.vars[f"kick{a}"].get()))) for a in TURN_ANGLES}
        except ValueError:
            return None, "회전값은 숫자로 입력하세요."
        dead = self.dead_us()
        if not dead < u <= 400:
            return None, f"회전 세기: 데드존({dead}) 초과 ~ 400 µs"
        if not 50 <= rev <= 300:
            return None, "후진 계수: 50~300 %"
        for a, (t, k) in vals.items():
            if t < 0 or k < 0:
                return None, f"{a}°: 회전·쳐주기 ms는 0 이상"
        return [f"AU {u} {rev}"] + [f"AK {a} {t} {k}" for a, (t, k) in vals.items()], None

    def apply_turn(self):
        self.apply(self.turn_lines, "회전값 전송 · 아래 '보드 회전값'으로 적용 확인")

    def turn_test(self, angle, direction):
        problem = self.ready_for_command()
        if not problem and self.model.state not in NEUTRAL_STATES:
            problem = "주행/시험 중이에요. 먼저 정지하세요."
        if problem:
            self.set_feedback(problem)
            return
        lines, problem = self.turn_lines()
        if problem:
            self.set_feedback(problem)
            return
        sent = self.model.turns.get(angle)
        typed = (int(float(self.vars[f"turn{angle}"].get())), int(float(self.vars[f"kick{angle}"].get())))
        if self.model.turn_us is not None and (sent != typed or self.model.turn_us != int(float(self.vars["turn_us"].get()))
                                               or self.model.turn_rev != int(float(self.vars["turn_rev"].get()))):
            for line in lines:            # typed values differ from the board: send them first
                self.send(line)
            self.save_settings()
        line = f"AT {angle} {direction}"
        name = "시계" if direction > 0 else "반시계"
        if self.send(line):
            self.pending = (line, time.monotonic(), self.model.state)
            text = f"{angle}° {name} · {typed[0]}ms + 쳐주기 {typed[1]}ms · 세기 {self.vars['turn_us'].get()} · 후진 {self.vars['turn_rev'].get()}% ({TURN_HOW[angle]})"
            self.turn_last.config(text="마지막 실험: " + text)
            self.set_feedback("회전 실험 " + text)
            if self.recorder:
                self.recorder.event(self.model, f"turn test {angle} {name} {typed[0]}/{typed[1]}/{self.vars['turn_us'].get()}/rev{self.vars['turn_rev'].get()}")

    # ------------------------------------------------------------ actions
    def scan(self):
        self.scan_btn.state(["disabled"])
        self.status.config(text="BOAT_AUTO 검색 중 (5초)… 처음이면 macOS Bluetooth 권한을 허용하세요.")

        def work():
            try:
                found = ble_link.discover_sync()
                self.root.after(0, lambda: self._scan_done(found, None))
            except Exception as exc:  # noqa: BLE001
                self.root.after(0, lambda: self._scan_done([], exc))
        threading.Thread(target=work, daemon=True).start()

    def _scan_done(self, found, error):
        self.scan_btn.state(["!disabled"])
        if error:
            self.status.config(text=f"검색 실패 · {error} · 시스템 설정 > 개인정보 보호 > Bluetooth에서 터미널 허용 확인")
            return
        self.devices = found
        self.device_box["values"] = [f"{n}  ({rssi} dBm)  {a}" for n, a, rssi in found]
        if found:
            self.device_box.current(0)
            self.status.config(text=f"{len(found)}개 발견 · 선택 후 연결")
        else:
            self.status.config(text="장치 없음 · BOAT_AUTO 펌웨어/전원 확인, 폰 앱이 연결돼 있으면 해제")

    def toggle_connect(self):
        if self.link:
            self.disconnect("사용자 연결 해제")
            return
        index = self.device_box.current()
        if index < 0:
            self.status.config(text="먼저 검색해서 장치를 고르세요.")
            return
        name, address, _ = self.devices[index]
        self.model = BoardModel()
        self.splitter = LineSplitter()
        self.history = []
        self.recorder = Recorder(LOG_DIR)
        self.recorder.event(self.model, f"connect {name} {address}")
        self.log_label.config(text="기록 중: " + self.recorder.path)
        self.link = ble_link.BoatLink(address)
        self.connect_btn.config(text="연결 해제")
        self.status.config(text=f"{name} 연결 중…")

    def disconnect(self, why):
        if self.link:
            link, self.link = self.link, None
            threading.Thread(target=link.close, daemon=True).start()
        if self.recorder:
            self.recorder.event(self.model, "disconnect " + why)
            self.recorder.close()
            self.log_label.config(text=f"기록 저장됨 ({self.recorder.rows}줄): {self.recorder.path}")
            self.recorder = None
        self.connect_btn.config(text="연결")
        self.status.config(text=why)
        self.pending = None

    def send(self, line, event=True):
        if not self.link or not self.link.connected:
            self.set_feedback("연결되지 않았어요.")
            return False
        ok = self.link.send(line)
        if ok and event and self.recorder:
            self.recorder.event(self.model, "cmd " + line)
        return ok

    def ready_for_command(self):
        now = time.monotonic()
        if not self.link or not self.link.connected:
            return "연결되지 않았어요."
        if self.model.version != 4:
            return "V 4 펌웨어 응답 대기 중이에요."
        if not self.model.fresh("U", now):
            return "주행 상태(U) 수신 대기 중이에요."
        return None

    def action(self, command):
        problem = self.ready_for_command()
        st = self.model.state
        if not problem and st not in NEUTRAL_STATES:
            problem = "주행/시험 중이에요. 먼저 정지하세요."
        warn = ""
        if not problem and command == "AS":   # V4.4 starts anyway; just say what it will see
            now = time.monotonic()
            missing = [n for n, s in zip(SENSOR_NAMES[:4], self.model.sensors[:4]) if s.display(now) is None]
            if missing:
                warn = " · 측면 없음: " + ", ".join(missing) + " (보이는 벽 기준/직진으로 출발)"
        if problem:
            self.set_feedback(problem)
            return
        if self.send(command):
            self.pending = (command, time.monotonic(), st)
            self.set_feedback(("귀환(후진) 요청 · Space로 멈추세요" if command == "AR" else "전진 출발 요청") + " · 보드 응답 대기…" + warn)

    # ---------------------------------------------------------- joystick
    def pad_drag(self, event):
        x = max(-1.0, min(1.0, (event.x - 85) / 75))
        y = max(-1.0, min(1.0, (85 - event.y) / 75))
        self.joy = (x, y)

    def pad_release(self):
        self.joy = (0.0, 0.0)

    def joy_key(self, name, down):
        (self.joy_keys.add if down else self.joy_keys.discard)(name)

    def set_key_pct(self, pct):
        self.key_pct = pct
        self.key_label.config(text=f"방향키 세기: {pct}% (1/2/3 키 = 70/85/100%)")

    def joy_state(self):
        """(direction, pct): the pad wins while dragged, else the arrow keys at the chosen step."""
        x, y = self.joy
        if x or y:
            d = joy_direction(x, y)
            return d, (joy_strength(x, y) if d else 0)
        kx = sum(JOY_KEYS[n][0] for n in self.joy_keys)
        ky = sum(JOY_KEYS[n][1] for n in self.joy_keys)
        d = joy_direction(max(-1, min(1, kx)), max(-1, min(1, ky)))
        return d, (self.key_pct if d else 0)

    def joy_pwm(self):
        return joy_pwm_for(*self.joy_state())

    def joy_tick(self, now):
        left, right = self.joy_pwm()
        moving = (left, right) != (1500, 1500)
        st = self.model.state
        usable = bool(self.link and self.link.connected) and self.model.version == 4 and (st in NEUTRAL_STATES or st == 10)
        d, pct = self.joy_state()
        what = f"{JOY_DIR_NAMES[d]} {pct}%" if d else "중립"
        self.joy_label.config(text=f"{what} · 왼 {left} / 오 {right} µs" + ("" if usable or not moving else " · 지금은 사용 불가(주행 중/미연결)"))
        if moving and usable:
            if now - self.joy_sent_at >= JOY_PERIOD_S:
                if not self.joy_active and self.recorder:
                    self.recorder.event(self.model, "joystick start")
                self.joy_active = True
                self.send(f"J {left} {right}", event=False)
                self.joy_sent_at = now
        elif self.joy_active:
            self.joy_active = False
            if self.link and self.link.connected:
                self.send("J 1500 1500", event=False)   # immediate neutral; board also times out
            if self.recorder:
                self.recorder.event(self.model, "joystick stop")
        self.draw_pad()

    def draw_pad(self):
        c = self.pad
        c.delete("all")
        import math
        for r, w in ((75, 2), (52.5, 1), (30, 1), (7.5, 1)):     # 100% / 85% / 70% / neutral rings
            c.create_oval(85 - r, 85 - r, 85 + r, 85 + r, outline="#34424f", width=w)
        for k in range(8):                                       # sector borders at 22.5 + 45k deg
            a = math.radians(22.5 + 45 * k)
            c.create_line(85 + 7.5 * math.cos(a), 85 - 7.5 * math.sin(a), 85 + 75 * math.cos(a), 85 - 75 * math.sin(a), fill="#26313b")
        d, pct = self.joy_state()
        if d:                                                    # knob snapped to the chosen direction and ring
            n = math.hypot(*d)
            rr = {70: 30, 85: 52.5, 100: 75}[pct] - 10
            px, py = 85 + d[0] / n * rr, 85 - d[1] / n * rr
        else:
            px, py = 85, 85
        c.create_oval(px - 14, py - 14, px + 14, py + 14, fill=ACCENT if self.joy_active else "#456072", outline="")

    def stop_motors(self):
        self.joy, self.joy_keys = (0.0, 0.0), set()
        self.joy_active = False
        if self.link and self.link.connected:
            self.send("AE")
            self.set_feedback("모터 정지 명령 전송")
        self.pending = None

    # ------------------------------------------------------------ settings
    def geometry_lines(self):
        try:
            canal, stop, bl, br, span = (round(float(self.vars[k].get().replace(",", ".")) * 10)
                                         for k in ("canal", "stop", "base_l", "base_r", "span"))
        except ValueError:
            return None, "치수는 숫자(cm)로 입력하세요."
        if not (800 <= canal <= 6000 and 200 <= stop <= 1000 and 50 <= bl <= 1000 and 50 <= br <= 1000
                and 100 <= span <= 1000 and span < canal - 200):
            return None, "범위: 수로 80~600, 정지 20~100, 앞뒤 5~100, 센서폭 10~100cm"
        return [f"G {canal} {stop}", f"B {bl} {br}", f"W {span}"], None

    def pid_lines(self):
        try:
            kp, ki, kd, dead, straight, top, minf, trim, sms, sgroup = (int(float(self.vars[k].get())) for k in
                                                                 ("kp", "ki", "kd", "dead", "straight", "max", "minf", "trim", "straight_ms", "sgroup"))
            brake = int(float(self.vars["brake"].get()))
            fb = int(float(self.vars["fb"].get()))
            cdeg = int(float(self.vars["cdeg"].get()))
        except ValueError:
            return None, "PID·속도는 숫자로 입력하세요."
        if not (0 <= kp <= 3000 and 0 <= ki <= 2000 and 0 <= kd <= 2000):
            return None, "범위: Kp 0~3000, Ki 0~2000, Kd 0~2000"
        if not 20 <= dead <= 150:
            return None, "데드존: 20~150 µs"
        if not (1500 + dead + 11 <= straight <= top <= 1900):
            return None, f"속도: {1500 + dead + 11} ≤ 직진 ≤ 상한 ≤ 1900 µs (데드존 {dead})"
        if minf not in (0, 1):
            return None, "작은값 필터는 0 또는 1"
        if not (-20 <= trim <= 20 and 0 <= sms <= 240000):
            return None, "왼쪽 보정 -20~20%, 출발 직진 0~240000ms"
        if sgroup not in (0, 1):
            return None, "동시측정은 0 또는 1"
        if not 0 <= brake <= 5000:
            return None, "역회전 0~5000ms"
        if fb not in (0, 1):
            return None, "한센서 보정은 0 또는 1"
        if not 3 <= cdeg <= 20:
            return None, "중앙각 3~20°"
        return [f"Z {dead}", f"P {kp} {ki} {kd}", f"S {straight} {top}", f"Y {minf}", f"R {trim} {sms}", f"O {sgroup}", f"AB {brake}", f"AF {fb}", f"AD {cdeg}"], None

    def dead_us(self):
        if self.model.dead is not None:
            return self.model.dead
        try:
            return int(float(self.vars["dead"].get()))
        except (ValueError, KeyError):
            return DEAD_US

    def apply_geometry(self):
        self.apply(self.geometry_lines, "치수 전송 · 위 설정 표시값으로 적용 확인")

    def apply_pid(self):
        self.apply(self.pid_lines, "PID·속도 전송 · 'PID' 줄 게인과 속도 표시로 적용 확인")

    def apply(self, make, done_text):
        lines, problem = make()
        if problem:
            self.set_feedback(problem)
            return
        self.save_settings()
        if self.model.state not in NEUTRAL_STATES:
            self.set_feedback("파일에는 저장 · 보드에는 모터 중립 상태에서만 적용돼요.")
            return
        for line in lines:
            self.send(line)
        self.set_feedback(done_text + " · settings.txt 저장")

    def save_settings(self):
        try:
            settings_file.save(SETTINGS_PATH, {k: v.get() for k, v in self.vars.items()})
        except OSError as exc:
            self.set_feedback(f"settings.txt 저장 실패: {exc}")

    def load_settings(self, initial=False, send=False):
        try:
            values, problems = settings_file.load(SETTINGS_PATH)
        except OSError as exc:
            self.set_feedback(f"settings.txt 읽기 실패: {exc}")
            return
        for field, value in values.items():
            if field in self.vars:
                self.vars[field].set(value)
        if problems:
            self.set_feedback("settings.txt: " + "; ".join(problems))
        elif not initial:
            self.set_feedback("settings.txt 읽음")
        if send:
            self.settings_sent_for = None   # resend on the next tick if connected and neutral

    def auto_configure(self):
        """Once per (connection, reconnect): the board may have rebooted to its defaults."""
        link = self.link
        if not (link and link.connected) or self.model.version != 4 or self.model.state not in NEUTRAL_STATES:
            return
        key = (id(link), link.reconnects)
        if self.settings_sent_for == key or not self.model.fresh("U", time.monotonic()):
            return
        lines = []
        for make in (self.geometry_lines, self.pid_lines, self.turn_lines, self.scan_lines):
            part, problem = make()
            if problem:
                self.set_feedback("자동 전송 안 함 · " + problem)
                self.settings_sent_for = key
                return
            lines += part
        for line in lines:
            self.send(line)
        self.settings_sent_for = key
        self.status.config(text="연결됨 · settings.txt 값 전송 (" + ", ".join(lines) + ")")

    def open_settings(self):
        if not os.path.exists(SETTINGS_PATH):
            self.save_settings()
        os.system(f'open -e "{SETTINGS_PATH}"')

    def open_logs(self):
        os.makedirs(LOG_DIR, exist_ok=True)
        os.system(f'open "{LOG_DIR}"')

    def set_feedback(self, text):
        self.feedback = text
        self.feedback_at = time.monotonic()
        self.feedback_label.config(text=text)

    def on_close(self):
        if self.link and self.link.connected:
            self.link.send("AE")
            time.sleep(0.15)
        self.disconnect("종료")
        self.root.after(300, self.root.destroy)

    # ------------------------------------------------------------ loop
    def tick(self):
        now = time.monotonic()
        link = self.link
        if link:
            link.ui_alive = now
            self.drain(link)
            if link.closed and self.link is link:
                self.disconnect("연결 끊김 · 보드는 모터를 정지합니다" + (f" ({link.error})" if link.error else ""))
        self.check_pending(now)
        self.auto_configure()
        self.joy_tick(now)
        if self.feedback and not self.pending and now - self.feedback_at > 8:
            self.set_feedback("")
        self.render(now)
        self.root.after(TICK_MS, self.tick)

    def drain(self, link):
        for _ in range(400):
            try:
                item = link.inbox.get_nowait()
            except queue.Empty:
                break
            t, data = item
            if t == "event":
                self.status.config(text=data)
                if self.recorder:
                    self.recorder.event(self.model, data)
                continue
            if t == "sent":
                continue
            for line in self.splitter.feed(data):
                kind = self.model.feed(line, t)
                if kind:
                    self.scan_feed(kind, line, t)
                if kind == "XS" and self.recorder and self.model.scan_result != getattr(self, "_last_scan", None):
                    self._last_scan = self.model.scan_result
                    if self.model.scan_result and self.model.scan_result[2]:
                        self.recorder.event(self.model, "scan " + scan_text(self.model.scan_result), t)
                if kind == "XC" and self.recorder:
                    self.recorder.event(self.model, "perf", t)
                if kind == "D" and self.recorder:
                    self.recorder.distance(self.model, line, t)
                elif kind == "U" and self.recorder and self._last_u != line:
                    self.recorder.event(self.model, "status " + line)
                if kind == "U":
                    self._last_u = line
                if kind == "N" and self.model.heading10 is not None:
                    self.history.append((t, self.model.heading10 / 10, self.model.center_mm / 10))
        self.history = [h for h in self.history if now_minus(h[0]) <= 20]

    def check_pending(self, now):
        if not self.pending:
            return
        command, sent_at, before = self.pending
        st, reason = self.model.state, self.model.reason
        started = {13} if command.startswith("AT ") else {"AC": {8, 2}, "AS": {4, 5, 15}, "AR": {12}}.get(command, {9})
        if st in started and (st != before or command != "AC"):
            self.pending = None
            self.set_feedback("" if command in ("AC", "AS") else self.feedback)
            return
        if now - sent_at > ACTION_WAIT_S:
            self.pending = None
            why = REASON_NAMES[reason] if reason and reason < len(REASON_NAMES) else "응답 없음"
            self.set_feedback(f"보드가 시작하지 않았어요 · 사유: {why}")

    def render(self, now):
        m = self.model
        connected = bool(self.link and self.link.connected)
        valid = sum(1 for s in m.sensors if s.display(now) is not None)
        if connected:
            self.conn_info.config(text=f"{APP_VERSION} · 펌웨어 V{m.version or '?'} · 거리 {m.d_rate(now):.1f}개/초 · 유효 {valid}/5"
                                       f" · 쓰기 {self.link.writes_ok} · 지연 {self.link.write_timeouts} · 재연결 {self.link.reconnects}")
        elif self.link:
            self.conn_info.config(text=f"{APP_VERSION} · 재연결 시도 {self.link.reconnects}회 · 모터는 보드가 정지")
        else:
            self.conn_info.config(text=f"{APP_VERSION} · 연결 대기")
        stage = m.state_text(now) if connected else ("재연결 중…" if self.link else "연결 안 됨")
        if connected and m.version not in (None, 4):
            stage = f"V4 펌웨어가 아님 (V{m.version})"
        self.stage.config(text=stage)
        self.motors.config(text=f"명령 PWM: 왼 {m.left_us} / 오 {m.right_us} µs" if connected and m.fresh("M", now)
                           else "명령 PWM: 왼 — / 오 —")
        if connected and m.heading10 is not None and m.fresh("N", now):
            self.nav.config(text=f"진행 각도 {m.heading10 / 10:+.1f}° / 중앙 편차 {m.center_mm / 10:+.1f}cm  (+ = 오른쪽)")
        else:
            self.nav.config(text="진행 각도 — / 중앙 편차 —  (측면 4개·수로 형상이 맞아야 계산)")
        if m.gains:
            p = m.pid if m.pid and m.fresh("Q", now) else ("—", "—", "—")
            sp = (f"   속도 직진 {m.speed[0]} / 상한 {m.speed[1]}" + (f" · 데드존 ±{m.dead}" if m.dead is not None else "")
                  + (f" · 작은값 {'켬' if m.min_filter else '끔'}" if m.min_filter is not None else "")
                  + (f" · 왼쪽 {m.trim[0]:+d}% · 출발 직진 {m.trim[1] / 1000:g}s" if m.trim else "")
                  + (f" · 초음파 {'동시 3그룹' if m.sonar_grouped else '하나씩 5개'}" if m.sonar_grouped is not None else "")
                  + (f" · 역회전 {m.brake_ms / 1000:g}s" if m.brake_ms is not None else "")
                  + (f" · 한센서 보정 {'켬' if m.fallback else '끔'}" if m.fallback is not None else "")
                  + (f" · 중앙각 {m.center_deg}°" if m.center_deg is not None else "")) if m.speed else ""
            self.pid_info.config(text=f"PID 보정 µs: P {p[0]} · I {p[1]} · D {p[2]}   게인 Kp {m.gains[0]} Ki {m.gains[1]} Kd {m.gains[2]}{sp}")
        else:
            self.pid_info.config(text="PID: H/Q 미수신 · V4.4 펌웨어인지 시리얼 부팅 로그 확인")
        if connected and m.state in (4, 12, 15) and m.mode is not None and m.fresh("C", now):
            name = MODE_NAMES[m.mode] if m.mode < len(MODE_NAMES) else f"모드 {m.mode}"
            if m.state == 15 and m.mode in (13, 14) and m.turn_angle:
                name += f" {m.turn_angle}° {'시계' if m.turn_dir > 0 else '반시계'}"
            self.stage.config(text=f"{stage} · {name}")
        if m.scan_result and m.scan_result[2]:
            self.scan_label.config(text="360° 결과: " + scan_text(m.scan_result))
        if m.direction is not None and m.fresh("F", now):
            self.front_info.config(text=f"출구 방향: {'확인됨' if m.direction else '미확인'} · 정면 추적: "
                                        f"{'시작' if m.front_tracked else '2m 이내 포착 대기'}"
                                        f" · 설정 수로 {fmt_cm(m.canal)} 정지 {fmt_cm(m.stop)} 앞뒤 {fmt_cm(m.base_l)}/{fmt_cm(m.base_r)} 폭 {fmt_cm(m.span)}")
        iv = [s.interval_ms() for s in m.sensors]
        self.timing.config(text="갱신 ms · " + " / ".join(f"{n} {'—' if v is None else f'{v:.0f}'}" for n, v in zip(SENSOR_NAMES, iv))
                           + "   누락 " + " ".join(f"{s.misses}/{s.count}" for s in m.sensors))
        pf = m.perf
        if connected and pf and m.perf_at and now - m.perf_at <= 2.5:
            self.perf_label.config(text=f"시간(최근 1초 최대) · 제어 {pf.get('ctl_work', 0) / 1000:.2f}ms (주기 {pf.get('ctl_gap', 0) / 1000:.0f}ms)"
                                        f" · 초음파 {pf.get('sonar_work', 0) / 1000:.1f}ms (간격 {pf.get('sonar_gap', 0) / 1000:.0f}ms)"
                                        f" · 전송 {pf.get('tele_work', 0) / 1000:.1f}ms · 무응답: Echo없음 {pf.get('no_rise', 0)} / 반사없음 {pf.get('no_echo', 0)}")
        else:
            self.perf_label.config(text="시간 측정: V4.12 펌웨어에서 표시")
        st = m.state if connected and m.fresh("U", now) else None
        ok = st is not None and m.version == 4
        set_enabled(self.start_btn, ok and st in NEUTRAL_STATES)
        set_enabled(self.return_btn, ok and st in NEUTRAL_STATES)
        set_enabled(self.stop_btn, connected)
        for b in self.turn_buttons:
            set_enabled(b, ok and st in NEUTRAL_STATES)
        if m.turn_us is not None and m.turns:
            self.turn_board.config(text=f"보드 회전값: 세기 ±{m.turn_us}" + (f" · 후진 {m.turn_rev}%" if m.turn_rev is not None else "") + " · " + " · ".join(
                f"{a}° {m.turns[a][0]}+{m.turns[a][1]}" for a in TURN_ANGLES if a in m.turns) + " ms")
        if not self.pending and not self.feedback and st is not None:
            self.feedback_label.config(text=hint(st, m.prepared))
        elif not self.feedback:
            self.feedback_label.config(text="")
        self.draw_boat(now)
        self.draw_chart(now)
        if self.scan_win is not None and not self.scan_win.closed:
            self.scan_win.update(now)

    def draw_boat(self, now):
        c, m = self.canvas, self.model
        c.delete("all")
        cx = 180

        HELD = "#6f7d8a"

        def shown(i):
            return m.sensors[i].shown(now)

        def val(i):
            s = shown(i)
            if s is None:
                return "—", TEXT
            return (f"{s[0] / 10:.1f}" + (f" ·{s[1]}" if s[1] else "")), (HELD if s[1] else TEXT)

        def dist(i):
            s = shown(i)
            return None if s is None else s[0]
        c.create_text(cx, 22, text="정면", fill=MUTED, font=("Apple SD Gothic Neo", 15))
        txt, col = val(4)
        c.create_text(cx, 55, text=txt, fill=col, font=("Apple SD Gothic Neo", 30, "bold"))
        f = m.sensors[4].display(now)
        if f is not None and m.stop and f <= m.stop * 1.5:
            c.create_text(cx, 82, text="정지 거리 근접", fill=RED, font=("Apple SD Gothic Neo", 12))
        c.create_rectangle(cx - 19, 120, cx + 19, 300, fill=PANEL, outline="")
        c.create_polygon(cx - 18, 130, cx, 100, cx + 18, 130, fill="#425c78")
        c.create_text(cx, 215, text="선체", fill=MUTED)
        span = VIEW_MAX_MM   # fixed scale (no jumping); values beyond it sit at the end of the bar

        def x(i, side):
            return cx + side * (29 + min(dist(i) or 0, span) / span * 130)
        for side, front in ((-1, 0), (1, 2)):
            rear = front + 1
            pts = []
            for i, y in ((front, 150), (rear, 270)):
                s = shown(i)
                if s is not None:
                    xi = x(i, side)
                    c.create_line(cx + side * 19, y, xi, y, fill="#456072", width=1.5, dash=(3, 3) if s[1] else None)
                    if s[0] > VIEW_MAX_MM:   # off the scale: hollow marker at the end
                        c.create_oval(xi - 5, y - 5, xi + 5, y + 5, outline=WARN, width=2)
                    else:
                        c.create_oval(xi - 4, y - 4, xi + 4, y + 4, fill=HELD if s[1] else ACCENT, outline="")
                    pts.append((xi, y, bool(s[1])))
            if len(pts) == 2:
                held = pts[0][2] or pts[1][2]
                c.create_line(*pts[0][:2], *pts[1][:2], fill=HELD if held else ACCENT, width=3)
        for i, (tx, ty, anchor) in enumerate([(8, 125, "w"), (8, 320, "w"), (352, 125, "e"), (352, 320, "e")]):
            c.create_text(tx, ty - 24, text=SENSOR_NAMES[i], anchor=anchor, fill=MUTED, font=("Apple SD Gothic Neo", 14))
            txt, col = val(i)
            c.create_text(tx, ty, text=txt, anchor=anchor, fill=col, font=("Apple SD Gothic Neo", 22, "bold"))
        for (fr, rr, base, tx, anchor) in ((0, 1, m.base_l or 100, 8, "w"), (2, 3, m.base_r or 100, 352, "e")):
            a = m.side_angle_deg(fr, rr, base, now)
            c.create_text(tx, 360, anchor=anchor, fill=MUTED, font=("Apple SD Gothic Neo", 12),
                          text="참고 기울기 —" if a is None else f"참고 기울기 {a:+.1f}°")
        c.create_text(cx, 390, text=f"단위 cm · 막대 {VIEW_MAX_MM // 10}cm 고정(넘으면 끝에 빈 원) · 회색 ·n = 무응답 n번째", fill=MUTED, font=("Apple SD Gothic Neo", 11))

    def draw_chart(self, now):
        c = self.chart
        c.delete("all")
        w, h = 360, 150
        c.create_line(0, h / 2, w, h / 2, fill="#34424f")
        for label, y in (("+20", 8), ("-20", h - 8)):
            c.create_text(4, y, text=label, anchor="w", fill=MUTED, font=("Apple SD Gothic Neo", 9))
        for idx, color in ((1, ACCENT), (2, WARN)):
            pts = []
            for t, *vals in self.history:
                age = now - t
                if age <= 20:
                    pts += [w - age / 20 * w, h / 2 - max(-20, min(20, vals[idx - 1])) / 20 * (h / 2 - 4)]
            if len(pts) >= 4:
                c.create_line(*pts, fill=color, width=2)


def scan_text(result):
    centre, width, samples, plan = result
    if centre < 0:
        return f"트인 구간 못 찾음(또는 {width}°로 좁음) → 회전 없이 출발 · 표본 {samples}"
    turn = "회전 없음" if abs(plan) < 7.5 else f"{abs(plan)}° {'시계' if plan > 0 else '반시계'} 쪽으로"
    return f"트인 구간 가운데 {centre}° · 폭 {width}° · 표본 {samples} · {turn}"


def now_minus(t):
    return time.monotonic() - t


def fmt_cm(mm):
    return "—" if mm is None else f"{mm / 10:g}"


def set_enabled(button, enabled):
    button.state(["!disabled"] if enabled else ["disabled"])


def hint(state, prepared):
    return {
        0: "배를 출구 쪽으로 대략 평행하게 놓고 출발 (달리면서 벽을 찾아 보정)",
        2: "정지 상태 · 출발 가능",
        4: "양쪽 벽 기준 전진 중 · Space = 정지",
        5: "도착 · 앞쪽에 열린 방향 없음(또는 도착 확인 꺼짐/횟수 끝) · 배를 다시 놓고 출발",
        6: "정지됨 · 배를 다시 놓고 출발",
        7: "오류 정지 · 사유 확인 후 다시 출발",
        9: "프로펠러 시험 중 (1.5초)",
        10: "수동 조종 중 · 떼면 중립",
        11: "정면 정지 거리 도달 · 역회전 후 정지",
        12: "귀환(후진) 중 · 벽 보며 뒤로 · 멈추려면 Space",
        15: "출발 방향 찾기 · 360° 돌며 정면 측정 → 트인 구간 가운데로 회전 → 출발 · Space = 정지",
        13: "회전 실험 중 · 회전 → 0.1초 중립 → 반대로 쳐서 정지 · Space = 정지",
    }.get(state, STATE_NAMES[state] if state < len(STATE_NAMES) else "")


def main():
    root = tk.Tk()
    root.minsize(1340, 780)
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
