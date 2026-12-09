"""360° 출발 측정 보기 (Mac 1.29).

ScanTrace: 보드가 360° 도는 동안(상태 15, 모드 13) 들어온 정면 값을 시간과 함께 모은다.
  각도 = 회전 방향 × 360 × 지난 시간 / 360° 회전 시간 (보드와 같은 '시간에 비례' 가정).
  판정·목표는 보드가 보낸 XS(가운데·폭·표본·계획)를 쓰고, XS 전에는 같은 방식으로 미리 계산해 보여 준다.
ScanView: 별도 창에 그림. 회전 중엔 실시간, 끝나면 트임 구간·목표 화살표·조각 회전 애니메이션.
"""
import math
import time

PIECES = (180, 90, 45, 30, 15)   # V4.28


def plan_pieces(plan_cw):
    """Board's pieces (clockwise +): largest of 180/90/45/30/15 that fits within 7.5°, until under 7.5°."""
    r, out = float(plan_cw), []
    while abs(r) >= 7.5 and len(out) < 8:
        a = abs(r)
        piece = next((p for p in PIECES if p <= a + 7.5), 15)
        d = 1 if r > 0 else -1
        out.append((piece, d))
        r -= d * piece
    return out


def norm180(a):
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


class ScanTrace:
    def __init__(self):
        self.reset()

    def reset(self):
        self.active = False          # collecting (spin running)
        self.t0 = None
        self.turn_ms = 16500
        self.dir = 1
        self.far_mm = 2500
        self.min_deg = 40
        self.skip_s = 0.2            # first part of the spin not recorded (V4.26)
        self.samples = []            # (spin angle 0..360 along the spin, mm or -1)
        self.result = None           # XS: (centre, width, samples, plan)
        self.done_at = None          # when the spin ended (for the piece animation)
        self.stop_a = 0              # V4.28: where the spin stopped (deg along the spin; 0 = full turn)
        self.arrival = False         # V4.29: the 360 after an arrival stop
        self.fwd_deg = 120

    def start(self, now, turn_ms, direction, far_mm, min_deg, skip_ms=200):
        self.reset()
        self.active, self.t0 = True, now
        self.turn_ms = max(1, int(turn_ms or 16500))
        self.dir = 1 if direction is None or direction >= 0 else -1
        self.far_mm = far_mm or 2500
        self.min_deg = min_deg or 40
        self.skip_s = (200 if skip_ms is None else skip_ms) / 1000.0

    def spin_angle(self, now):
        """Angle reached along the spin (0..360), time based."""
        if self.t0 is None:
            return 0.0
        return max(0.0, min(360.0, 360.0 * (now - self.t0) * 1000.0 / self.turn_ms))

    def add(self, now, mm):
        if self.active and now - self.t0 >= self.skip_s:
            a = self.spin_angle(now)
            if a < 360.0:
                self.samples.append((a, mm))

    def stop(self, now):
        if self.active:
            self.active, self.done_at = False, now

    def is_open(self, mm):
        return mm < 20 or mm > self.far_mm

    def preview(self):
        """Same rule as the board: longest circular run of open samples -> (centre, width) along the spin, or None."""
        n = len(self.samples)
        if n < 4:
            return None
        flags = [self.is_open(mm) for _, mm in self.samples]
        if all(flags) or not any(flags):
            return None
        best_len, best_start = 0, 0
        for i in range(n):
            if not flags[i] or flags[i - 1]:
                continue
            length = 0
            while length < n and flags[(i + length) % n]:
                length += 1
            if length > best_len:
                best_len, best_start = length, i
        a0, a1 = self.samples[best_start][0], self.samples[(best_start + best_len - 1) % n][0]
        span = (a1 - a0) % 360.0
        width = round(span + 360.0 / n)
        centre = round(a0 + span / 2) % 360
        if width < self.min_deg or width >= 360:
            return None
        return centre, width

    def target(self):
        """(centre along spin, width, plan clockwise) from XS if present, else the preview; None if no target."""
        if self.result:
            c, w, _n, plan = self.result
            return None if c < 0 else (c, w, plan)
        p = self.preview()
        if not p:
            return None
        c, w = p
        return c, w, round(norm180(self.dir * c))


class ScanView:
    """Popup window; call update(now) from the app's tick."""
    W, H, R = 440, 520, 170

    def __init__(self, tk, root, trace, colors):
        self.tk, self.trace, self.c = tk, trace, colors
        self.win = tk.Toplevel(root)
        self.win.title("360° 출발 측정")
        self.win.configure(bg=colors["BG"])
        self.canvas = tk.Canvas(self.win, width=self.W, height=self.H, bg=colors["BG"], highlightthickness=0)
        self.canvas.pack()
        self.replay_from = None       # wall time when a replay started
        self.closed = False
        self.win.protocol("WM_DELETE_WINDOW", self.close)

    def close(self):
        self.closed = True
        try:
            self.win.destroy()
        except Exception:   # noqa: BLE001
            pass

    def replay(self, now):
        self.replay_from = now

    # screen helpers: 0° = start heading (up), clockwise positive
    def xy(self, a_cw, r):
        cx, cy = self.W / 2, 40 + self.R + 10
        rad = math.radians(a_cw)
        return cx + r * math.sin(rad), cy - r * math.cos(rad)

    def update(self, now):
        if self.closed:
            return
        t, cv, col = self.trace, self.canvas, self.c
        cv.delete("all")
        cx, cy = self.xy(0, 0)
        R = self.R
        # replay: show samples progressively over 4s
        if self.replay_from is not None:
            frac = min(1.0, (now - self.replay_from) / 4.0)
            if frac >= 1.0 and now - self.replay_from > 7.0:
                self.replay_from = None
        else:
            frac = None
        shown_upto = 360.0 if frac is None else 360.0 * frac
        spin_now = t.spin_angle(now) if t.active else (shown_upto if frac is not None else 360.0)
        # open arc (target) once known
        tgt = t.target() if not t.active and frac in (None, 1.0) else None
        if tgt:
            c, w, plan = tgt
            c_cw = t.dir * c
            start_cw = c_cw - w / 2
            cv.create_arc(cx - R, cy - R, cx + R, cy + R, start=90 - (start_cw + w), extent=w, style="pieslice",
                          fill=col["OPEN_BG"], outline="")
        # rings: far threshold and 1m steps
        max_mm = max(t.far_mm * 1.25, 1000)
        for mm, dash in ((1000, (2, 4)), (2000, (2, 4)), (t.far_mm, None)):
            if mm <= max_mm:
                r = R * mm / max_mm
                cv.create_oval(cx - r, cy - r, cx + r, cy + r, outline=col["GRID"], dash=dash)
        cv.create_text(cx + 4, cy - R * t.far_mm / max_mm - 8, text=f"트임 {t.far_mm / 10:g}cm", fill=col["MUTED"], anchor="w", font=("Apple SD Gothic Neo", 10))
        cv.create_oval(cx - R, cy - R, cx + R, cy + R, outline=col["GRID"], width=2)
        for a in range(0, 360, 45):
            x, y = self.xy(a, R + 14)
            cv.create_text(x, y, text=f"{norm180(a):+.0f}°" if a else "0°", fill=col["MUTED"], font=("Apple SD Gothic Neo", 10))
        # samples
        for a, mm in t.samples:
            if a > shown_upto:
                break
            a_cw = t.dir * a
            if t.is_open(mm):
                x0, y0 = self.xy(a_cw, R - 10)
                x1, y1 = self.xy(a_cw, R)
                cv.create_line(x0, y0, x1, y1, fill=col["OPEN"], width=3)
            else:
                x, y = self.xy(a_cw, R * min(mm, max_mm) / max_mm)
                cv.create_oval(x - 3, y - 3, x + 3, y + 3, fill=col["WALL"], outline="")
        # heading: sweep during the spin/replay, then the piece animation toward the planned heading
        heading = t.dir * spin_now
        title = "360° 회전하며 정면 측정 중…" if t.active else ("다시 보기" if frac is not None and frac < 1 else "측정 결과")
        if t.arrival:
            title = "도착 후 360° 확인 · " + title
            for edge in (-t.fwd_deg, t.fwd_deg):          # forward range considered after an arrival
                ex, ey = self.xy(edge, R)
                cv.create_line(cx, cy, ex, ey, fill=col["GRID"], dash=(6, 4))
        lines = []
        if tgt:
            c, w, plan = tgt
            pieces = plan_pieces(plan)
            start = t.dir * t.stop_a                      # heading where the spin stopped (0 after a full turn)
            final = start + sum(p * d for p, d in pieces)
            goal = norm180(t.dir * c)
            ax, ay = self.xy(goal, R + 2)
            cv.create_line(cx, cy, ax, ay, fill=col["TARGET"], width=3, arrow="last")
            tx, ty = self.xy(goal, R * 0.55)
            cv.create_text(tx, ty, text=f"목표 {goal:+.0f}°", fill=col["TARGET"], font=("Apple SD Gothic Neo", 13, "bold"))
            if pieces:
                fx, fy = self.xy(final, R * 0.85)
                cv.create_line(cx, cy, fx, fy, fill=col["TEXT"], dash=(4, 3))
            # animate the hull from the stop heading to the final heading over 2s after the result appears
            ref = t.done_at if frac is None else self.replay_from + 4.0
            k = 0.0 if ref is None else max(0.0, min(1.0, (now - ref - 0.5) / 2.0))
            heading = start + (final - start) * k
            side = "시계" if plan > 0 else "반시계"
            where = "한 바퀴 돌고" if t.stop_a == 0 else f"{norm180(start):+.0f}°에서 멈추고"
            lines.append(f"트인 구간 가운데 {goal:+.0f}° · 폭 {w}° · 표본 {len(t.samples)} · {where}")
            if pieces:
                lines.append(f"{abs(plan)}° {side} 쪽으로 → " + " + ".join(f"{p}° {'시계' if d > 0 else '반시계'}" for p, d in pieces)
                             + f" · 남는 오차 {plan - sum(p * d for p, d in pieces):+d}°")
            else:
                lines.append(f"{plan:+d}° → 7.5° 이내라 회전 없이 출발")
        elif not t.active and t.arrival and t.result:
            lines.append(f"앞쪽(±{t.fwd_deg}°)에 열린 방향 없음 → 도착 정지")
        elif not t.active and (t.result or len(t.samples) >= 4):
            lines.append("트인 구간 못 찾음(또는 최소폭보다 좁음) → 회전 없이 출발")
        # hull
        hx, hy = self.xy(heading, 34)
        lx, ly = self.xy(heading + 140, 16)
        rx, ry = self.xy(heading - 140, 16)
        cv.create_polygon(hx, hy, lx, ly, rx, ry, fill=col["ACCENT"], outline="")
        if t.active:
            sx, sy = self.xy(heading, R)
            cv.create_line(cx, cy, sx, sy, fill=col["ACCENT"], dash=(3, 3))
        cv.create_text(self.W / 2, 18, text=title, fill=col["TEXT"], font=("Apple SD Gothic Neo", 15, "bold"))
        y = cy + R + 34
        for line in lines + ["초록 트임 · 주황 벽(거리) · 빨강 목표 · 점선 회전 후 방향"]:
            cv.create_text(self.W / 2, y, text=line, fill=col["MUTED"] if line.startswith("초록") else col["TEXT"],
                           font=("Apple SD Gothic Neo", 11 if line.startswith("초록") else 12), width=self.W - 20)
            y += 24
