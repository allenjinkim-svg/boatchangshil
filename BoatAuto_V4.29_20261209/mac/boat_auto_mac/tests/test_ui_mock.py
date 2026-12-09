import sys, types, time
from unittest import mock
import os; sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
class Var:
    def __init__(self, value=None): self.v = value
    def get(self): return self.v
    def set(self, v): self.v = v
tkm = mock.MagicMock(); tkm.IntVar = Var; tkm.StringVar = Var
ttkm = mock.MagicMock()
for n in ("Combobox",):
    pass
sys.modules["tkinter"] = tkm; sys.modules["tkinter.ttk"] = ttkm; sys.modules["tkinter.messagebox"] = mock.MagicMock()
tkm.ttk = ttkm
import boat_auto_mac as app_mod
root = mock.MagicMock()
import tempfile as _tf; app_mod.SETTINGS_PATH = os.path.join(_tf.mkdtemp(), 'settings.txt')  # never touch the real file
app = app_mod.App(root)
# fake connected link
class L:
    connected = True; closed = False; error = None; writes_ok = 3; write_timeouts = 0; reconnects = 0; ui_alive = 0
    def __init__(self): import queue; self.inbox = queue.Queue(); self.sent = []
    def send(self, line): self.sent.append(line); return True
    def close(self, timeout=1): self.closed = True
link = L(); app.link = link
import tempfile; app_mod.LOG_DIR = tempfile.mkdtemp()
from boat_protocol import Recorder
app.recorder = Recorder(app_mod.LOG_DIR)
t = time.monotonic()
for line in [b"V 4\n", b"U 0 0 0\n", b"M 1500 1500\n", b"N 12 -30\n", b"F 0 0\n", b"G 1180 400\n", b"B 100 100\n", b"K 240 0\n", b"H 430 150 300\n", b"Q 0 0 0\n"] + [f"D {i} {450+i} {i}\n".encode() for i in range(5)]:
    link.inbox.put((t, line))
app.tick()
assert link.sent[:23] == ["G 2100 1000", "B 180 180", "W 140"] + ["Z 60", "P 168 90 220", "S 1600 1750", "Y 1", "R 5 1000", "O 1", "AB 1000", "AF 1", "AD 12"] + ["AU 100 115", "AK 15 900 600", "AK 30 1600 600", "AK 45 2300 1000", "AK 90 4700 1000", "AK 180 9000 1000", "AK 360 16500 900"] + ["AY 1 1 1", "AX 3", "AZ 2500 40 200", "AV 1 120 3"], link.sent  # auto from settings.txt
app.action("AS"); assert link.sent[-1] == "AS", link.sent
link.inbox.put((time.monotonic(), b"U 4 0 0\n")); app.tick()
link.inbox.put((time.monotonic(), b"U 6 1 0\n")); app.tick()
assert not hasattr(app, "propeller")   # Mac 1.24: propeller test panel removed
app.apply_pid(); assert link.sent[-9:] == ["Z 60", "P 168 90 220", "S 1600 1750", "Y 1", "R 5 1000", "O 1", "AB 1000", "AF 1", "AD 12"], link.sent[-9:]
app.apply_geometry(); assert link.sent[-3:] == ["G 2100 1000", "B 180 180", "W 140"], link.sent
app.action("AR"); assert link.sent[-1] == "AR", link.sent[-3:]
link.inbox.put((time.monotonic(), b"U 12 0 0\n")); app.tick(); assert app.pending is None
app.stop_motors(); assert link.sent[-1] == "AE"
# joystick: drag up -> J forward stream; release -> J 1500 1500; key Right -> clockwise; not while cruising
class Ev:
    def __init__(self, x, y): self.x, self.y = x, y
link.inbox.put((time.monotonic(), b"U 6 1 0\n")); app.tick()
link.inbox.put((time.monotonic(), b"S 1580 1590 60 0\n")); app.tick(); assert app.model.dead == 60 and app.model.min_filter == 0
link.inbox.put((time.monotonic(), b"XA 85 20010\n")); link.inbox.put((time.monotonic(), b"XB 26100 65200\n")); link.inbox.put((time.monotonic(), b"XC 1200 2 5\n")); link.inbox.put((time.monotonic(), b"D 0 1300 77 452\n")); app.tick(); assert app.model.perf["no_echo"] == 5 and app.model.sensors[0].rise_us == 452
link.inbox.put((time.monotonic(), b"R 0 3000 1 1000\n")); link.inbox.put((time.monotonic(), b"C 5\n")); link.inbox.put((time.monotonic(), b"XF 1 12\n")); app.tick(); assert app.model.fallback == 1 and app.model.center_deg == 12; assert app.model.trim == (0, 3000) and app.model.mode == 5 and app.model.sonar_grouped == 1 and app.model.brake_ms == 1000
app.pad_drag(Ev(85, 10)); app.joy_sent_at = 0; app.tick(); assert link.sent[-1] == "J 1750 1750", link.sent[-1]   # up, 100%
app.pad_drag(Ev(85, 47.5)); app.joy_sent_at = 0; app.tick(); assert link.sent[-1] == "J 1723 1723", link.sent[-1]   # up, 85%
app.pad_drag(Ev(100, 70)); app.joy_sent_at = 0; app.tick(); assert link.sent[-1] == "J 1801 1591", link.sent[-1]  # up-right, 70%
app.pad_drag(Ev(88, 82)); app.joy_sent_at = 0; app.tick(); assert link.sent[-1] == "J 1500 1500", link.sent[-1]   # inside 0.10: neutral
app.pad_release(); app.tick(); assert link.sent[-1] == "J 1500 1500"
app.joy_key("Right", True); app.joy_sent_at = 0; app.tick(); assert link.sent[-1] == "J 1626 1374", link.sent[-1]  # key 70%
app.set_key_pct(100); app.joy_key("Up", True); app.joy_sent_at = 0; app.tick(); assert link.sent[-1] == "J 1900 1600", link.sent[-1]
app.joy_key("Up", False); app.set_key_pct(70)
app.joy_key("Right", False); app.tick(); assert link.sent[-1] == "J 1500 1500"
link.inbox.put((time.monotonic(), b"U 4 0 0\n")); app.tick(); n = len(link.sent)
app.pad_drag(Ev(85, 10)); app.joy_sent_at = 0; app.tick(); assert len(link.sent) == n; app.pad_release(); app.tick()
link.inbox.put((time.monotonic(), b"U 6 1 0\n")); app.tick()
# rejection path: AC with board refusing (reason 4) -> feedback after 1.5s
app.action("AS"); assert link.sent[-1] == "AS"; app.pending = ("AS", time.monotonic() - 2, 6)
link.inbox.put((time.monotonic(), b"U 6 4 0\n")); app.tick(); assert "측면 거리 미수신" in app.feedback, app.feedback
app.render(time.monotonic()); app.draw_boat(time.monotonic()); app.draw_chart(time.monotonic())
link.inbox.put((time.monotonic(), b"U 6 0 0\n"))
# local pre-check: missing side value blocks start with a reason
link.inbox.put((time.monotonic(), b"D 1 -1 99\n")); app.tick(); n=len(link.sent); app.action("AS")
assert len(link.sent)==n+1 and "왼쪽 뒤" in app.feedback, app.feedback
link.inbox.put((time.monotonic(), b"U 4 0 0\n")); link.inbox.put((time.monotonic(), b"C 2\n")); app.tick()
link.closed = True; app.tick(); assert app.link is None and app.recorder is None
import settings_file
open(app_mod.SETTINGS_PATH, "w", encoding="utf-8").write("kp = 200  # test\nstraight_us = 1600\nbogus line\n")
app.load_settings(); assert app.vars["kp"].get() == "200" and app.vars["straight"].get() == "1600" and "형식" in app.feedback
vals, probs = settings_file.load(app_mod.SETTINGS_PATH); assert vals["kd"] == "220" and len(probs) == 1
app.vars["kd"].set("180"); app.save_settings(); assert settings_file.load(app_mod.SETTINGS_PATH)[0]["kd"] == "180"
# V4.18 turn test panel
link2 = L(); app.link = link2; app.recorder = Recorder(app_mod.LOG_DIR)
for line in [b"V 4\n", b"U 0 0 0\n", b"XU 150 100\n", b"XK 45 600 150\n", b"XK 90 1200 200\n", b"XK 180 2400 250\n", b"XK 360 14000 900\n", b"S 1600 1710 60 1\n"]:
    link2.inbox.put((time.monotonic(), line))
app.settings_sent_for = (id(link2), 0); app.tick()
assert app.model.turn_us == 150 and app.model.turns[180] == (2400, 250)
for k, v in (("turn_rev", "100"), ("turn_us", "150"), ("turn45", "600"), ("kick45", "150"), ("turn90", "1200"), ("kick90", "200"), ("turn180", "2400"), ("kick180", "250"), ("turn360", "14000"), ("kick360", "900")):
    app.vars[k].set(v)
app.turn_test(90, 1); assert link2.sent[-1] == "AT 90 1" and len(link2.sent) == 1, link2.sent   # same values: no resend
assert "90° 시계" in app.feedback
link2.inbox.put((time.monotonic(), b"U 13 0 0\n")); app.tick(); assert app.pending is None
app.turn_test(45, -1); assert "주행/시험 중" in app.feedback
link2.inbox.put((time.monotonic(), b"U 0 0 0\n")); app.tick()
app.vars["turn90"].set("1100"); app.turn_test(90, -1)
assert link2.sent[-8:] == ["AU 150 100", "AK 15 900 600", "AK 30 1600 600", "AK 45 600 150", "AK 90 1100 200", "AK 180 2400 250", "AK 360 14000 900", "AT 90 -1"], link2.sent
app.vars["turn_us"].set("60"); app.apply_turn(); assert "데드존" in app.feedback
app.vars["turn_us"].set("150"); app.vars["kick45"].set("-1"); app.apply_turn(); assert "0 이상" in app.feedback
app.vars["kick45"].set("150"); n = len(link2.sent); app.apply_turn(); assert link2.sent[n:] == ["AU 150 100", "AK 15 900 600", "AK 30 1600 600", "AK 45 600 150", "AK 90 1100 200", "AK 180 2400 250", "AK 360 14000 900"]
app.vars["turn360"].set("60000"); app.vars["kick360"].set("10000"); n = len(link2.sent); app.apply_turn(); assert link2.sent[-1] == "AK 360 60000 10000"
app.vars["turn360"].set("120000"); app.apply_turn(); assert link2.sent[-1] == "AK 360 120000 10000", link2.sent[-1]; app.vars["turn360"].set("14000"); app.vars["kick360"].set("900")
link2.inbox.put((time.monotonic(), b"XK 360 14000 900\n")); app.tick(); assert app.model.turns[360] == (14000, 900)
app.turn_test(360, 1); assert link2.sent[-1] == "AT 360 1", link2.sent[-3:]
link2.inbox.put((time.monotonic(), b"U 0 0 0\n")); app.tick(); app.pending = None
# settings.txt: above 1900 is corrected to 1900 with a note; sections written
open(app_mod.SETTINGS_PATH, "w", encoding="utf-8").write("max_us = 1950\nturn90_ms = 1300\n")
vals, probs = settings_file.load(app_mod.SETTINGS_PATH); assert vals["max"] == "1900" and vals["turn90"] == "1300" and "1900" in probs[0]
settings_file.save(app_mod.SETTINGS_PATH, vals); txt = open(app_mod.SETTINGS_PATH, encoding="utf-8").read()
assert "# ── 회전 (회전 실험으로 맞춤) ──" in txt and "turn90_ms = 1300" in txt and "max_us = 1900" in txt
# V4.19 first wall: settings, validation, telemetry and decision display/logging
assert "fw_dir" not in app.vars and not any(l.startswith(("AW", "AV", "AG", "AQ")) for l in link2.sent)   # Mac 1.26: first wall removed
assert app.model.feed("XE 11 1 90 -1", 0) is None   # V4.24: first-wall telemetry gone
# V4.21 scan start
link2.inbox.put((time.monotonic(), b"U 0 0 0\n")); app.tick()
app.vars["scan_dir"].set("2"); app.apply_scan(); assert "스캔방향" in app.feedback
app.vars["scan_dir"].set("-1"); app.vars["scan_far"].set("300"); n = len(link2.sent); app.apply_scan(); assert link2.sent[n:] == ["AY 1 -1 1", "AX 3", "AZ 3000 40 200", "AV 1 120 3"], link2.sent[n:]
for line in [b"U 15 0 0\n", b"C 13\n", b"XY 1 -1 3000 40\n", b"XS 175 150 72 180\n"]:
    link2.inbox.put((time.monotonic(), line))
app.tick(); m = app.model
assert m.state == 15 and m.mode == 13 and m.scan == {"start": 1, "dir": -1, "far_mm": 3000, "min_deg": 40} and m.scan_result == (175, 150, 72, 180)
assert app._last_scan == (175, 150, 72, 180)
assert app_mod.scan_text((175, 150, 72, 180)).endswith("180° 시계 쪽으로") and "회전 없이" in app_mod.scan_text((-1, 20, 70, 0)) and "회전 없음" in app_mod.scan_text((355, 80, 70, -5))
assert m.feed("XS 1 2 3", 0) is None
link2.inbox.put((time.monotonic(), b"U 0 0 0\n")); app.tick(); app.pending = None
app.action("AS"); link2.inbox.put((time.monotonic(), b"U 15 0 0\n")); app.tick(); assert app.pending is None
assert app.model.feed("XK 360 600000 20000", 0) == "XK" and app.model.turns[360] == (600000, 20000)
# V4.25 reverse factor
link2.inbox.put((time.monotonic(), b"U 0 0 0\n")); app.tick(); app.pending = None
app.vars["turn_rev"].set("40"); app.apply_turn(); assert "후진 계수" in app.feedback
app.vars["turn_rev"].set("130"); n = len(link2.sent); app.apply_turn(); assert link2.sent[n] == "AU 150 130", link2.sent[n:]
assert app.model.feed("XU 150 130", 0) == "XU" and app.model.turn_rev == 130 and app.model.feed("XU 150", 0) == "XU" and app.model.turn_rev is None
# Mac 1.29: 360° measurement picture — collects front readings during state 15 / mode 13, result from XS
import scan_view
assert scan_view.plan_pieces(175) == [(180, 1)] and scan_view.plan_pieces(-110) == [(90, -1), (15, -1)] and scan_view.plan_pieces(135) == [(90, 1), (45, 1)] and scan_view.plan_pieces(20) == [(15, 1)] and scan_view.plan_pieces(75) == [(45, 1), (30, 1)] and scan_view.plan_pieces(5) == []
link2.inbox.put((time.monotonic(), b"U 0 0 0\n")); app.tick(); app.pending = None
link2.inbox.put((time.monotonic(), b"XK 360 2000 100\n")); link2.inbox.put((time.monotonic(), b"XY 1 1 2500 25\n")); app.tick()
link2.inbox.put((time.monotonic(), b"U 15 0 0\n")); link2.inbox.put((time.monotonic(), b"C 13\n")); app.tick()
tr = app.trace
assert tr.active and tr.turn_ms == 2000 and tr.dir == 1 and app.scan_win is not None
t0 = tr.t0
for k in range(10):                      # 10 front readings over the 2s spin: open at k = 2..4
    tt = t0 + 0.25 + k * 0.17
    link2.inbox.put((tt, f"D 4 {-1 if 2 <= k <= 4 else 900} {k}\n".encode()))
link2.inbox.put((t0 + 1.95, b"C 13\n")); app.tick()
assert len(tr.samples) == 10 and tr.target() is not None
c, w, plan = tr.target(); assert 100 < c < 170 and w >= 25, (c, w, plan)
link2.inbox.put((t0 + 2.2, b"C 14\n")); app.tick(); assert not tr.active and tr.done_at
link2.inbox.put((t0 + 2.5, b"XS 95 100 10 95\n")); app.tick(); assert tr.result == (95, 100, 10, 95) and tr.target() == (95, 100, 95)
app.scan_win.update(time.monotonic()); app.show_scan(); assert app.scan_win.replay_from is not None
link2.inbox.put((time.monotonic(), b"U 4 0 0\n")); app.tick(); assert not app._scan_running
assert app.model.feed("XZ 300", 0) == "XZ" and app.model.scan["skip_ms"] == 300 and app.model.scan["far_mm"] == 2500
tr2 = scan_view.ScanTrace(); tr2.start(10.0, 2000, 1, 2500, 25, 200); tr2.add(10.1, 900); tr2.add(10.25, 900); assert len(tr2.samples) == 1
# Mac 1.31 real-time scan
assert app.model.feed("XT 1 4 255", 0) == "XT" and app.model.scan["rt"] == 1 and app.model.scan["confirm"] == 4 and app.model.scan["stop_angle"] == 255
assert "가운데 175°" in app_mod.scan_text((175, 146, 40, -80)) and "못 찾음" in app_mod.scan_text((-1, 20, 80, 0))
tr3 = scan_view.ScanTrace(); tr3.start(0, 14000, 1, 2500, 40); tr3.add(1, 900); tr3.stop(2); tr3.result = (175, 146, 5, -80); tr3.stop_a = 255
assert tr3.target() == (175, 146, -80)
v = scan_view.ScanView(tkm, root, tr3, app.SCAN_COLORS); v.update(5.0)
app.vars["scan_confirm"].set("0"); app.apply_scan(); assert "연속막힘" in app.feedback; app.vars["scan_confirm"].set("3")
# Mac 1.33 arrival 360
assert app.model.feed("XV 1 120 3 1 2", 0) == "XV" and app.model.arrive == {"on": 1, "fwd_deg": 120, "max": 3, "count": 1, "decision": 2}
assert app.model.feed("XV 1 120 3", 0) is None
link2.inbox.put((time.monotonic(), b"U 0 0 0\n")); app.tick(); app.pending = None
app.vars["arr_fwd"].set("200"); app.apply_scan(); assert "앞범위" in app.feedback; app.vars["arr_fwd"].set("120")
link2.inbox.put((time.monotonic(), b"U 11 10 0\n")); app.tick()
link2.inbox.put((time.monotonic(), b"U 15 0 0\n")); link2.inbox.put((time.monotonic(), b"C 13\n")); app.tick()
assert app.trace.active and app.trace.arrival and app.trace.fwd_deg == 120
app.scan_win.update(time.monotonic())
link2.inbox.put((time.monotonic(), b"C 14\n")); app.tick(); link2.inbox.put((time.monotonic() + 0.1, b"XS -1 0 50 0\n")); app.tick()
app.scan_win.update(time.monotonic() + 1)
link2.inbox.put((time.monotonic(), b"U 5 10 0\n")); app.tick(); assert not app._scan_running
print("UI smoke OK; rows recorded")
