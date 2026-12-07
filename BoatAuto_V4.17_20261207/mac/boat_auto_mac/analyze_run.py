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


MODE_GROUPS = [("정지", {"0", "2", "5", "6", "7"}), ("수동", {"10"}), ("프로펠러 시험", {"9"}),
               ("자율", {"4"}), ("역회전 제동", {"11"})]


def _q(values, p):
    v = sorted(values)
    return v[min(len(v) - 1, int(p * (len(v) - 1) + 0.5))] if v else None


def timing_report(rows):
    """V4.12 timing probe, split by mode: where does time go, and what kind of sonar miss is it."""
    lines = []
    has_perf = any(r.get("event") == "perf" for r in rows)
    has_rise = any(r.get("rise_us") for r in rows)
    if not has_perf and not has_rise:
        return ["  (시간 측정 없음 · V4.12 펌웨어 + Mac 1.12 기록에서 나옴)"]
    head = f"  {'모드':<8}{'제어ms 중앙/최대':>16}{'제어주기 최대':>12}{'초음파ms 최대':>13}{'측정간격ms 중앙/최대':>20}{'전송ms 최대':>11}{'수신간격ms 중앙/95%':>20}{'무응답':>7}{'Echo없음':>9}{'반사없음':>9}{'rise µs':>8}"
    lines.append(head)
    for name, states in MODE_GROUPS:
        perf = [r for r in rows if r.get("event") == "perf" and r["state"] in states]
        d = [r for r in rows if r["sensor"] and r["state"] in states]
        if not perf and not d:
            continue
        def col(key):
            return [num(r.get(key)) for r in perf if num(r.get(key)) is not None]
        cw, cg, sw, sg, tw = (col(k) for k in ("ctl_work_us", "ctl_gap_us", "sonar_work_us", "sonar_gap_us", "tele_work_us"))
        gaps, last = [], {}
        for r in d:
            t = num(r["time_s"])
            if r["sensor"] in last and t - last[r["sensor"]] < 2:
                gaps.append(1000 * (t - last[r["sensor"]]))
            last[r["sensor"]] = t
        side = [r for r in d if r["sensor"] in ("LF", "LR", "RF", "RR")]
        miss = [r for r in side if num(r["mm"]) is not None and num(r["mm"]) < 0]
        norise = sum(1 for r in miss if r.get("rise_us") == "0")
        noecho = sum(1 for r in miss if r.get("rise_us") not in ("", "0", None))
        rises = [num(r["rise_us"]) for r in side if r.get("rise_us") not in ("", "0", None)]

        def ms(v, digits=1):
            return "—" if v is None else f"{v / 1000:.{digits}f}"
        lines.append(f"  {name:<8}{ms(_q(cw, .5), 2) + '/' + ms(max(cw) if cw else None, 2):>16}{ms(max(cg) if cg else None, 0):>12}"
                     f"{ms(max(sw) if sw else None):>13}{ms(_q(sg, .5), 0) + '/' + ms(max(sg) if sg else None, 0):>20}{ms(max(tw) if tw else None):>11}"
                     f"{(f'{_q(gaps, .5):.0f}/{_q(gaps, .95):.0f}' if gaps else '—'):>20}"
                     f"{(f'{100 * len(miss) / len(side):.0f}%' if side else '—'):>7}{norise:>9}{noecho:>9}"
                     f"{(f'{_q(rises, .5):.0f}' if rises else '—'):>8}")
    lines.append("  읽는 법: 제어 수십µs면 계산 부담 없음 · 측정간격이 65ms보다 크게 벌어지면 loop가 밀림 · 전송이 수 ms면 BLE가 측정을 막음")
    lines.append("          Echo없음 = 센서가 Echo를 아예 안 올림(전원/잡음 의심) · 반사없음 = 쏘긴 했는데 반사가 안 옴(각도/거리/소리 간섭)")
    return lines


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
    single = sum(s.get("modes", {}).get(MODE_NAMES[k], 0) for k in (6, 7))
    if single > 0.3:
        tips.append(f"한 센서로만 위치 보정한 시간이 {100 * single:.0f}% → 앞뒤 쌍이 자주 깨짐: 각도(D)가 약해 흔들릴 수 있음, 센서부터 확인.")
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
        print("  ── 모드별 시간 측정 ──")
        for line in timing_report(rows):
            print(line)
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
