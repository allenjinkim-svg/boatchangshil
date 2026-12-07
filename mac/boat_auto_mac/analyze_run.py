"""주행 기록 요약 — PID 조정용.

사용: python3 analyze_run.py logs/boat_20261207_150102.csv   (파일 여러 개 가능, 생략하면 가장 최근 파일)
각 출발(cmd AS)부터 정지(도착/정지/오류)까지를 한 주행으로 나눠 다음을 출력한다.
  주행 시간, 끝난 상태/사유, 정지 직전 정면 거리, 진행각·중앙편차의 최대/RMS,
  중앙편차 부호가 바뀐 횟수(진동), 진동 주기 추정, 좌우 PWM 평균 차, I항 최종값,
  센서별 무응답 비율.
matplotlib가 있으면 --plot 으로 같은 이름의 .png 그래프를 만든다.
"""
import csv
import glob
import math
import os
import sys

from boat_protocol import MODE_NAMES, REASON_NAMES, STATE_NAMES, SENSOR_KEYS

HERE = os.path.dirname(os.path.abspath(__file__))


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def load(path):
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def split_runs(rows):
    runs, cur = [], None
    for r in rows:
        ev = r["event"]
        if ev == "cmd AS":
            if cur:
                runs.append(cur)
            cur = {"start": num(r["time_s"]), "rows": [], "end": None, "end_state": None, "end_reason": None}
            continue
        if cur is None:
            continue
        cur["rows"].append(r)
        st = num(r["state"])
        if ev.startswith("status U ") and cur["rows"]:
            parts = ev.split()
            s, reason = int(parts[2]), int(parts[3])
            if s in (5, 6, 7) and cur["end"] is None:
                cur["end"], cur["end_state"], cur["end_reason"] = num(r["time_s"]), s, reason
                runs.append(cur)
                cur = None
        elif ev.startswith("disconnect") and cur["end"] is None:
            cur["end"], cur["end_state"], cur["end_reason"] = num(r["time_s"]), None, None
            runs.append(cur)
            cur = None
        del st
    if cur:
        runs.append(cur)
    return runs


def zero_crossings(ts, ys, dead=15):
    """Sign changes of center offset outside a ±dead mm band, and mean half-period."""
    sign, last_t, flips, halves = 0, None, 0, []
    for t, y in zip(ts, ys):
        s = 1 if y > dead else (-1 if y < -dead else 0)
        if s and s != sign:
            if sign:
                flips += 1
                if last_t is not None:
                    halves.append(t - last_t)
            sign, last_t = s, t
    return flips, (2 * sum(halves) / len(halves) if halves else None)


def summarize(run):
    cruise = [r for r in run["rows"] if r["state"] == "4"]
    ts = [num(r["time_s"]) for r in cruise if num(r["heading_deg"]) is not None]
    hd = [num(r["heading_deg"]) for r in cruise if num(r["heading_deg"]) is not None]
    cy = [num(r["center_mm"]) for r in cruise if num(r["heading_deg"]) is not None]
    lr = [(num(r["left_us"]), num(r["right_us"])) for r in cruise if num(r["left_us"]) is not None]
    out = {}
    out["duration"] = (run["end"] or (num(run["rows"][-1]["time_s"]) if run["rows"] else run["start"])) - run["start"]
    out["end"] = ("미종료" if run["end_state"] is None else STATE_NAMES[run["end_state"]]) + (
        f" · {REASON_NAMES[run['end_reason']]}" if run["end_reason"] else "")
    fronts = [num(r["mm"]) for r in run["rows"] if r["sensor"] == "F" and num(r["mm"]) and num(r["mm"]) > 0]
    out["last_front"] = fronts[-1] if fronts else None
    if hd:
        out["max_heading"] = max(abs(h) for h in hd)
        out["rms_heading"] = math.sqrt(sum(h * h for h in hd) / len(hd))
        out["max_center"] = max(abs(c) for c in cy)
        out["rms_center"] = math.sqrt(sum(c * c for c in cy) / len(cy))
        out["flips"], out["period"] = zero_crossings(ts, cy)
    if lr:
        out["mean_diff"] = sum(l - r for l, r in lr) / len(lr)
        tops = [num(r.get("max_us")) for r in cruise if num(r.get("max_us"))]
        top = tops[-1] if tops else 1710
        out["sat"] = sum(1 for l, r in lr if max(l, r) >= top) / len(lr)
    iv = [num(r["i_us"]) for r in cruise if num(r["i_us"]) is not None]
    out["i_final"] = iv[-1] if iv else None
    miss = {}
    for key in SENSOR_KEYS:
        vals = [num(r["mm"]) for r in run["rows"] if r["sensor"] == key]
        miss[key] = (sum(1 for v in vals if v is not None and v < 0) / len(vals)) if vals else None
    out["miss"] = miss
    modes = [r.get("ctrl_mode") for r in cruise if r.get("ctrl_mode")]
    out["modes"] = {MODE_NAMES[int(k)]: modes.count(k) / len(modes) for k in sorted(set(modes))} if modes else {}
    gains = [(r["kp"], r["ki"], r["kd"]) for r in run["rows"] if r["kp"]]
    out["gains"] = gains[-1] if gains else None
    return out, (ts, hd, cy, lr, cruise)


def motor_noise(rows):
    """Side-sensor no-echo rate with motors at neutral vs driven (16:20 log: 4% vs ~50%)."""
    buckets = {False: [0, 0], True: [0, 0]}
    for r in rows:
        if r["sensor"] not in ("LF", "LR", "RF", "RR"):
            continue
        l, rr = num(r["left_us"]), num(r["right_us"])
        if l is None or rr is None:
            continue
        on = abs(l - 1500) > 30 or abs(rr - 1500) > 30
        buckets[on][0] += 1
        buckets[on][1] += num(r["mm"]) is not None and num(r["mm"]) < 0
    def pct(b):
        return "—" if not b[0] else f"{100 * b[1] / b[0]:.0f}% ({b[0]}개)"
    text = f"{pct(buckets[False])} vs {pct(buckets[True])}"
    if buckets[False][0] and buckets[True][0] and buckets[True][1] / buckets[True][0] > 2 * buckets[False][1] / buckets[False][0] + 0.1:
        text += " → 모터가 돌 때만 크게 늘어남: 전원·배선 잡음/진동 의심"
    return text


def advice(s):
    tips = []
    if "max_heading" not in s:
        return ["주행 중 진행각이 계산되지 않았어요 (측면 4개 값/수로 폭/센서 간격 설정 확인)."]
    if s["max_heading"] > 15:
        tips.append("최대 진행각이 15°를 넘었어요 → 벽 반사를 놓칠 위험. Kp 또는 Ki를 낮추거나 Kd를 조금 올려보세요.")
    if s.get("flips", 0) >= 4:
        tips.append("중앙선을 여러 번 넘나들었어요(진동) → Kp를 20~30% 낮추거나 Kd를 올려보세요.")
    if s.get("rms_center", 0) > 80 and s.get("flips", 0) <= 1:
        tips.append("한쪽으로 치우친 채 천천히 따라가요 → Kp를 20~30% 올려보세요.")
    if s.get("i_final") is not None and abs(s["i_final"]) >= 35:
        tips.append("I항이 한계(±40µs) 근처예요 → 좌우 추력 차가 커요. ESC 반응·프로펠러 확인, 필요하면 Ki를 올려보세요.")
    if s.get("sat", 0) > 0.3:
        tips.append("보정이 자주 한계에 닿아요 → 기준 속도가 높거나 배가 잘 안 돌아요.")
    blind = s.get("modes", {}).get(MODE_NAMES[4], 0)
    if blind > 0.1:
        tips.append(f"벽을 못 본 채 직진한 시간이 {100 * blind:.0f}% → 출발 자세/센서 각도부터 확인.")
    worst = max((v for v in s["miss"].values() if v is not None), default=0)
    if worst > 0.1:
        bad = [k for k, v in s["miss"].items() if v is not None and v > 0.1]
        tips.append(f"무응답 비율 높은 센서: {', '.join(bad)} → 배선·각도·간섭부터 확인 (PID 조정 전에).")
    return tips or ["눈에 띄는 문제 없음 → 같은 조건으로 2~3회 반복해 재현성을 보세요."]


def fmt(v, unit="", digits=1):
    return "—" if v is None else f"{v:.{digits}f}{unit}"


def plot(path, run_index, data):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ts, hd, cy, lr, cruise = data
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    t0 = ts[0] if ts else 0
    ax[0].plot([t - t0 for t in ts], hd)
    ax[0].set_ylabel("heading deg")
    ax[1].plot([t - t0 for t in ts], cy, color="tab:orange")
    ax[1].set_ylabel("center mm")
    tt = [num(r["time_s"]) - t0 for r in cruise if num(r["left_us"]) is not None]
    ax[2].plot(tt, [a for a, _ in lr], label="left")
    ax[2].plot(tt, [b for _, b in lr], label="right")
    ax[2].set_ylabel("PWM us")
    ax[2].legend()
    ax[2].set_xlabel("s after start")
    for a in ax:
        a.grid(alpha=.3)
    out = os.path.splitext(path)[0] + f"_run{run_index}.png"
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    return out


def main(argv):
    want_plot = "--plot" in argv
    paths = [a for a in argv if not a.startswith("--")]
    if not paths:
        files = sorted(glob.glob(os.path.join(HERE, "logs", "boat_*.csv")), key=os.path.getmtime)
        if not files:
            print("logs 폴더에 기록이 없어요.")
            return 1
        paths = [files[-1]]
    for path in paths:
        rows = load(path)
        runs = split_runs(rows)
        print(f"\n=== {os.path.basename(path)} · 주행 {len(runs)}회")
        print("  측면 무응답 · 모터 꺼짐 vs 켜짐: " + motor_noise(rows))
        for i, run in enumerate(runs, 1):
            s, data = summarize(run)
            g = s["gains"]
            print(f"\n[주행 {i}] {fmt(s['duration'], 's')} · 종료: {s['end']} · 게인 {'/'.join(g) if g else '—'}")
            print(f"  정면 마지막 유효값 {fmt(s['last_front'], 'mm', 0)}")
            print(f"  진행각 최대 {fmt(s.get('max_heading'), '°')} RMS {fmt(s.get('rms_heading'), '°')}"
                  f" · 중앙편차 최대 {fmt(s.get('max_center'), 'mm', 0)} RMS {fmt(s.get('rms_center'), 'mm', 0)}")
            print(f"  중앙선 교차 {s.get('flips', '—')}회 · 진동 주기 {fmt(s.get('period'), 's')}"
                  f" · 좌-우 PWM 평균 {fmt(s.get('mean_diff'), 'µs')} · 한계 도달 {fmt(100 * s['sat'] if 'sat' in s else None, '%', 0)}"
                  f" · I항 최종 {fmt(s.get('i_final'), 'µs', 0)}")
            if s["modes"]:
                print("  제어 방식 " + " · ".join(f"{k} {100 * v:.0f}%" for k, v in s["modes"].items()))
            print("  무응답 " + " ".join(f"{k} {fmt(100 * v if v is not None else None, '%', 0)}" for k, v in s["miss"].items()))
            for tip in advice(s):
                print("  → " + tip)
            if want_plot and data[0]:
                try:
                    print("  그래프: " + plot(path, i, data))
                except ImportError:
                    print("  (그래프는 matplotlib 설치 후: .venv/bin/pip install matplotlib)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
