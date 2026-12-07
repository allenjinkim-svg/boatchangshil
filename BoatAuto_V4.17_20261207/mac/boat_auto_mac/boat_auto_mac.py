"""모형선 자율주행 (Mac) — BOAT_AUTO V4.4 BLE 조종·센서 표시·주행 기록.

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

APP_VERSION = "Mac 1.18"
LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
SETTINGS_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "settings.txt")
BG, PANEL, TEXT, MUTED, ACCENT, WARN, RED, GOOD = ("#11161c", "#1d2630", "#e8eef4", "#8b9aa8",
                                                    "#4fc3f7", "#ffc36a", "#ff6c7a", "#7ddc8c")
ACTION_WAIT_S = 1.5
VIEW_MAX_MM = 1500        # side-bar scale fixed at 150cm (user 17:50)
JOY_PERIOD_S = 0.1        # J command rate while the stick is held (board times out at 0.4s)
JOY_KEYS = {"Up": (0, 1), "Down": (0, -1), "Left": (-1, 0), "Right": (1, 0)}
TICK_MS = 50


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
        self.joy_active = False
        self.joy_sent_at = 0.0
        self.settings_sent_for = None   # (link id, reconnect count) already configured
        root.title("모형선 자율주행 · " + APP_VERSION)
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        for key in ("<space>", "<Escape>"):
            root.bind(key, lambda _e: self.stop_motors())
        for name in JOY_KEYS:
            root.bind(f"<KeyPress-{name}>", lambda _e, n=name: self.joy_key(n, True))
            root.bind(f"<KeyRelease-{name}>", lambda _e, n=name: self.joy_key(n, False))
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

        # Sensor picture, same layout as the phone app.
        self.canvas = tk.Canvas(left, width=360, height=400, bg=BG, highlightthickness=0)
        self.canvas.pack()
        self.chart = tk.Canvas(left, width=360, height=150, bg=PANEL, highlightthickness=0)
        self.chart.pack(pady=(6, 0))
        ttk.Label(left, text="최근 20초 · 파랑 진행각(°) · 노랑 중앙편차(cm)", style="Muted.TLabel").pack()

        self.status = ttk.Label(right, text="보드 전원을 켜고 BOAT_AUTO를 검색하세요.", style="Muted.TLabel")
        self.status.pack(anchor="w")
        self.conn_info = ttk.Label(right, text="", style="Muted.TLabel")
        self.conn_info.pack(anchor="w")
        self.stage = ttk.Label(right, text="상태 미수신", style="Big.TLabel")
        self.stage.pack(anchor="w", pady=(6, 0))
        self.motors = ttk.Label(right, text="명령 PWM: 왼 — / 오 —")
        self.motors.pack(anchor="w")
        self.nav = ttk.Label(right, text="진행 각도 — / 중앙 편차 —")
        self.nav.pack(anchor="w")
        self.pid_info = ttk.Label(right, text="PID: —", style="Muted.TLabel")
        self.pid_info.pack(anchor="w")
        self.front_info = ttk.Label(right, text="", style="Warn.TLabel")
        self.front_info.pack(anchor="w")
        self.timing = ttk.Label(right, text="", style="Muted.TLabel")
        self.timing.pack(anchor="w")
        self.perf_label = ttk.Label(right, text="", style="Muted.TLabel")
        self.perf_label.pack(anchor="w")

        actions = ttk.Frame(right)
        actions.pack(fill="x", pady=(10, 0))
        self.start_btn = ttk.Button(actions, text="출발", command=lambda: self.action("AS"))
        self.return_btn = ttk.Button(actions, text="귀환(후진)", command=lambda: self.action("AR"))
        self.stop_btn = ttk.Button(actions, text="모터 정지 (Space)", style="Stop.TButton", command=self.stop_motors)
        for b in (self.start_btn, self.return_btn, self.stop_btn):
            b.pack(side="left", expand=True, fill="x", padx=2)
        self.feedback_label = ttk.Label(right, text="", style="Warn.TLabel", wraplength=520)
        self.feedback_label.pack(anchor="w", pady=(4, 0))

        test = ttk.Labelframe(right, text="프로펠러 시험 · 1.5초 회전 후 자동 정지 · 배를 고정하고 사용", padding=8)
        test.pack(fill="x", pady=(10, 0))
        row = ttk.Frame(test)
        row.pack(fill="x")
        ttk.Label(row, text="세기 ±µs").pack(side="left")
        self.test_offset = tk.IntVar(value=80)
        tk.Scale(row, from_=20, to=200, orient="horizontal", variable=self.test_offset, length=220,
                 bg=BG, fg=TEXT, troughcolor=PANEL, highlightthickness=0).pack(side="left", padx=6)
        ttk.Label(row, text="(보드 데드존 이하는 안 돔 · 처음 도는 세기 = 실제 데드존)", style="Muted.TLabel").pack(side="left")
        row2 = ttk.Frame(test)
        row2.pack(fill="x", pady=(6, 0))
        self.test_buttons = []
        for label, l, r in [("양쪽 전진", 1, 1), ("양쪽 후진", -1, -1), ("왼쪽만 전진", 1, 0),
                            ("오른쪽만 전진", 0, 1), ("제자리 시계", 1, -1)]:
            b = ttk.Button(row2, text=label, command=lambda l=l, r=r: self.propeller(l, r))
            b.pack(side="left", expand=True, fill="x", padx=2)
            self.test_buttons.append(b)

        joy = ttk.Labelframe(right, text="수동 조종 · 패드를 끌거나 방향키 · 떼면 바로 중립 · Space 정지", padding=8)
        joy.pack(fill="x", pady=(10, 0))
        self.pad = tk.Canvas(joy, width=170, height=170, bg=PANEL, highlightthickness=0)
        self.pad.pack(side="left")
        self.pad.bind("<ButtonPress-1>", self.pad_drag)
        self.pad.bind("<B1-Motion>", self.pad_drag)
        self.pad.bind("<ButtonRelease-1>", lambda _e: self.pad_release())
        side = ttk.Frame(joy)
        side.pack(side="left", fill="both", expand=True, padx=12)
        ttk.Label(side, text="최대 세기 ±µs").pack(anchor="w")
        self.joy_max = tk.IntVar(value=120)
        tk.Scale(side, from_=40, to=250, orient="horizontal", variable=self.joy_max, length=220,
                 bg=BG, fg=TEXT, troughcolor=PANEL, highlightthickness=0).pack(anchor="w")
        self.joy_label = ttk.Label(side, text="왼 1500 / 오 1500 µs", style="Muted.TLabel")
        self.joy_label.pack(anchor="w", pady=(6, 0))
        ttk.Label(side, text=f"위=전진 · 아래=후진 · 좌우=회전 · 살짝 밀면 데드존 바로 위부터\n"
                             "보드 출력 상한 1710µs · 주행 중에는 안 됨", style="Muted.TLabel").pack(anchor="w", pady=(4, 0))

        cfg = ttk.Labelframe(right, text="설정 (모터 중립일 때만 적용)", padding=8)
        cfg.pack(fill="x", pady=(10, 0))
        self.vars = {}
        fields = [("수로 폭 cm", "canal", "284"), ("정지 거리 cm", "stop", "50"), ("앞뒤 간격 왼 cm", "base_l", "10"),
                  ("앞뒤 간격 오 cm", "base_r", "10"), ("좌우 센서 폭 cm", "span", "24")]
        grid = ttk.Frame(cfg)
        grid.pack(fill="x")
        for i, (label, key, default) in enumerate(fields):
            ttk.Label(grid, text=label, style="Muted.TLabel").grid(row=i // 3, column=(i % 3) * 2, sticky="e", padx=(6, 2))
            self.vars[key] = tk.StringVar(value=default)
            ttk.Entry(grid, textvariable=self.vars[key], width=7).grid(row=i // 3, column=(i % 3) * 2 + 1, pady=2)
        ttk.Button(grid, text="치수 적용", command=self.apply_geometry).grid(row=1, column=5, sticky="w", padx=6)
        pid_row = ttk.Frame(cfg)
        pid_row.pack(fill="x", pady=(8, 0))
        pid_row2 = ttk.Frame(cfg)
        pid_row2.pack(fill="x", pady=(4, 0))
        for row, items in ((pid_row, [("Kp µs/m", "kp", "168"), ("Ki µs/(m·s)", "ki", "90"), ("Kd µs/rad", "kd", "150"),
                                      ("데드존 µs", "dead", "60"), ("직진 µs", "straight", "1590"), ("상한 µs", "max", "1600")]),
                           (pid_row2, [("작은값 0/1", "minf", "0"), ("왼쪽 보정 %", "trim", "0"), ("출발 직진 ms", "straight_ms", "3000"), ("동시측정 0/1", "sgroup", "1"), ("역회전 ms", "brake", "1000"), ("한센서 보정 0/1", "fb", "1"), ("중앙각 °", "cdeg", "12")])):
            for label, key, default in items:
                ttk.Label(row, text=label, style="Muted.TLabel").pack(side="left", padx=(6, 2))
                self.vars[key] = tk.StringVar(value=default)
                ttk.Entry(row, textvariable=self.vars[key], width=6).pack(side="left")
        ttk.Button(pid_row2, text="PID·속도 적용", command=self.apply_pid).pack(side="left", padx=8)
        file_row = ttk.Frame(cfg)
        file_row.pack(fill="x", pady=(8, 0))
        ttk.Button(file_row, text="설정 파일 열기(메모장)", command=self.open_settings).pack(side="left", padx=2)
        ttk.Button(file_row, text="설정 파일 읽기·전송", command=lambda: self.load_settings(send=True)).pack(side="left", padx=2)
        ttk.Label(file_row, text="settings.txt · 연결되면 자동 전송 · 적용하면 파일에 저장", style="Muted.TLabel").pack(side="left", padx=6)
        self.log_label = ttk.Label(right, text="기록: 연결하면 logs 폴더에 새 CSV를 만듭니다.", style="Muted.TLabel", wraplength=520)
        self.log_label.pack(anchor="w", pady=(8, 0))
        ttk.Button(right, text="기록 폴더 열기", command=self.open_logs).pack(anchor="w")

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

    def propeller(self, l_sign, r_sign):
        problem = self.ready_for_command()
        if not problem and self.model.state not in NEUTRAL_STATES:
            problem = "주행 중에는 프로펠러 시험을 할 수 없어요."
        if problem:
            self.set_feedback(problem)
            return
        o = self.test_offset.get()
        line = f"T {1500 + l_sign * o} {1500 + r_sign * o}"
        if self.send(line):
            self.pending = (line, time.monotonic(), self.model.state)
            self.set_feedback(f"프로펠러 시험 {line[2:]} µs · 1.5초")

    # ---------------------------------------------------------- joystick
    def pad_drag(self, event):
        x = max(-1.0, min(1.0, (event.x - 85) / 75))
        y = max(-1.0, min(1.0, (85 - event.y) / 75))
        self.joy = (x, y)

    def pad_release(self):
        self.joy = (0.0, 0.0)

    def joy_key(self, name, down):
        (self.joy_keys.add if down else self.joy_keys.discard)(name)

    def joy_vector(self):
        x, y = self.joy
        for name in self.joy_keys:
            dx, dy = JOY_KEYS[name]
            x, y = x + dx, y + dy
        return max(-1.0, min(1.0, x)), max(-1.0, min(1.0, y))

    def joy_pwm(self):
        """Tank mix; each motor starts just above the deadband like the old phone joystick."""
        turn, thr = self.joy_vector()
        left, right = thr + turn, thr - turn
        scale = max(1.0, abs(left), abs(right))
        top = self.joy_max.get()

        def us(v):
            v /= scale
            if abs(v) < 0.05:
                return 1500
            dead = self.dead_us()
            return int(round(1500 + (1 if v > 0 else -1) * (dead + abs(v) * max(0, top - dead))))
        return us(left), us(right)

    def joy_tick(self, now):
        left, right = self.joy_pwm()
        moving = (left, right) != (1500, 1500)
        st = self.model.state
        usable = bool(self.link and self.link.connected) and self.model.version == 4 and (st in NEUTRAL_STATES or st == 10)
        self.joy_label.config(text=f"왼 {left} / 오 {right} µs" + ("" if usable or not moving else " · 지금은 사용 불가(주행 중/미연결)"))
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
        c.create_oval(10, 10, 160, 160, outline="#34424f", width=2)
        c.create_line(85, 10, 85, 160, fill="#34424f")
        c.create_line(10, 85, 160, 85, fill="#34424f")
        x, y = self.joy_vector()
        px, py = 85 + x * 75, 85 - y * 75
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
        if not (1500 + dead + 11 <= straight <= top <= 1710):
            return None, f"속도: {1500 + dead + 11} ≤ 직진 ≤ 상한 ≤ 1710 µs (데드존 {dead})"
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
        for make in (self.geometry_lines, self.pid_lines):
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
        started = {"AC": {8, 2}, "AS": {4, 5}, "AR": {12}}.get(command, {9})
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
        if connected and m.state in (4, 12) and m.mode is not None and m.fresh("C", now):
            self.stage.config(text=f"{stage} · {MODE_NAMES[m.mode]}")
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
        for b in self.test_buttons:
            set_enabled(b, ok and st in NEUTRAL_STATES)
        if not self.pending and not self.feedback and st is not None:
            self.feedback_label.config(text=hint(st, m.prepared))
        elif not self.feedback:
            self.feedback_label.config(text="")
        self.draw_boat(now)
        self.draw_chart(now)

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
        5: "도착 · 배를 다시 놓고 출발",
        6: "정지됨 · 배를 다시 놓고 출발",
        7: "오류 정지 · 사유 확인 후 다시 출발",
        9: "프로펠러 시험 중 (1.5초)",
        10: "수동 조종 중 · 떼면 중립",
        11: "정면 정지 거리 도달 · 역회전 후 정지",
        12: "귀환(후진) 중 · 벽 보며 뒤로 · 멈추려면 Space",
    }.get(state, STATE_NAMES[state] if state < len(STATE_NAMES) else "")


def main():
    root = tk.Tk()
    root.minsize(980, 700)
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
