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
assert link.sent[:12] == ["G 2840 500", "B 100 100", "W 240", "Z 60", "P 168 90 150", "S 1590 1600", "Y 0", "R 0 3000", "O 1", "AB 1000", "AF 1", "AD 12"], link.sent  # auto from settings.txt
app.action("AS"); assert link.sent[-1] == "AS", link.sent
link.inbox.put((time.monotonic(), b"U 4 0 0\n")); app.tick()
app.propeller(1, -1); assert "주행 중" in app.feedback
link.inbox.put((time.monotonic(), b"U 6 1 0\n")); app.tick()
app.propeller(1, -1); assert link.sent[-1] == "T 1580 1420", link.sent
app.apply_pid(); assert link.sent[-9:] == ["Z 60", "P 168 90 150", "S 1590 1600", "Y 0", "R 0 3000", "O 1", "AB 1000", "AF 1", "AD 12"], link.sent[-9:]
app.apply_geometry(); assert link.sent[-3:] == ["G 2840 500", "B 100 100", "W 240"], link.sent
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
app.pad_drag(Ev(85, 10)); app.joy_sent_at = 0; app.tick(); assert link.sent[-1] == "J 1620 1620", link.sent[-1]
app.pad_drag(Ev(85, 47.5)); app.joy_sent_at = 0; app.tick(); assert link.sent[-1] == "J 1590 1590", link.sent[-1]
app.pad_release(); app.tick(); assert link.sent[-1] == "J 1500 1500"
app.joy_key("Right", True); app.joy_sent_at = 0; app.tick(); assert link.sent[-1] == "J 1620 1380", link.sent[-1]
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
vals, probs = settings_file.load(app_mod.SETTINGS_PATH); assert vals["kd"] == "150" and len(probs) == 1
app.vars["kd"].set("180"); app.save_settings(); assert settings_file.load(app_mod.SETTINGS_PATH)[0]["kd"] == "180"
print("UI smoke OK; rows recorded")
