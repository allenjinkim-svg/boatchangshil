"""settings.txt — 메모장(텍스트 편집기)으로 고치는 설정 파일.

형식: 한 줄에 `이름 = 값`. `#` 뒤는 설명. 모르는 이름은 무시한다.
프로그램은 시작할 때 이 파일을 읽어 화면 칸을 채우고, 보드에 연결되면 자동으로 보낸다.
화면에서 '적용'을 누르면 그 값이 이 파일에 다시 저장된다 (묶음별 제목 포함).
V4.18 기본값 = 사용자 settings.txt (12/08). 보드 출력 한계 1100~1900 (전진·후진 같음).
"""
import os

MAX_US_LIMIT = 1900

SECTIONS = [  # (title, [(key, screen field, default, comment)])
    ("치수", [
        ("canal_cm", "canal", "210", "수로 폭 cm"),
        ("stop_cm", "stop", "100", "정면 이 거리 안이면 역회전 후 정지 (cm, 20~100)"),
        ("base_l_cm", "base_l", "18", "왼쪽 앞뒤 센서 간격 cm"),
        ("base_r_cm", "base_r", "18", "오른쪽 앞뒤 센서 간격 cm"),
        ("span_cm", "span", "14", "좌우 센서 앞면 사이 폭 cm"),
    ]),
    ("속도 · PID", [
        ("kp", "kp", "168", "P 게인 us/m (중앙 편차)"),
        ("ki", "ki", "90", "I 게인 us/(m*s)"),
        ("kd", "kd", "220", "D 게인 us/rad (진행각)"),
        ("deadband_us", "dead", "60", "ESC 데드존 us: 1500±이 값까지는 안 돈다고 봄 (20~150)"),
        ("straight_us", "straight", "1600", "직진 명령 us (1500+데드존+11 이상)"),
        ("max_us", "max", "1750", "전진 상한 us (최대 1900, 넘으면 1900으로 고침)"),
        ("left_trim_pct", "trim", "5", "왼쪽 모터 출력 보정 % (-20~20, +면 왼쪽을 더 세게 → 오른쪽으로 돎)"),
        ("center_deg", "cdeg", "12", "중앙으로 기우는 최대 각도 ° (3~20). 클수록 중앙으로 빨리 감"),
    ]),
    ("출발 · 정지", [
        ("start_straight_ms", "straight_ms", "1000", "출발 후 조향 없이 직진하는 시간 ms (0~240000)"),
        ("brake_ms", "brake", "1000", "도착 시 후진 시간 ms (0이면 바로 중립, 최대 5000)"),
    ]),
    ("센서", [
        ("sonar_grouped", "sgroup", "1", "1 = 좌우 동시 3그룹(빠름), 0 = 하나씩 5개(비교용)"),
        ("fallback", "fb", "1", "1이면 앞뒤 한 쌍이 안 맞아도 남은 센서로 위치 보정"),
        ("min_filter", "minf", "1", "1이면 측면 센서마다 최근 0.45초 안 유효값 2개 중 작은 값"),
    ]),
    ("회전 (회전 실험으로 맞춤)", [
        ("turn_us", "turn_us", "100", "제자리 회전 세기 ±us (데드존보다 크게, 최대 400)"),
        ("turn_rev_pct", "turn_rev", "115", "뒤로 도는 쪽 모터 세기 계수 % (50~300). 회전 중심이 앞뒤로 밀리면 조절. 130 = 후진 쪽 1.3배"),
        ("turn15_ms", "turn15", "900", "15° 회전 시간 ms (V4.28, 추정값 — 회전 실험으로 맞춤)"),
        ("kick15_ms", "kick15", "600", "15° 끝에 쳐주는 시간 ms"),
        ("turn30_ms", "turn30", "1600", "30° 회전 시간 ms (V4.28, 추정값 — 회전 실험으로 맞춤)"),
        ("kick30_ms", "kick30", "600", "30° 끝에 쳐주는 시간 ms"),
        ("turn45_ms", "turn45", "2300", "45° 회전 시간 ms (양쪽 반대로, V4.22부터 — 다시 맞춰야 함). 회전·쳐주기 ms 제한 없음(0 이상)"),
        ("kick45_ms", "kick45", "1000", "45° 끝에 반대로 쳐주는 시간 ms (0 = 안 침)"),
        ("turn90_ms", "turn90", "4700", "90° 회전 시간 ms (양쪽 반대로)"),
        ("kick90_ms", "kick90", "1000", "90° 끝에 쳐주는 시간 ms"),
        ("turn180_ms", "turn180", "9000", "180° 회전 시간 ms (양쪽 반대로)"),
        ("kick180_ms", "kick180", "1000", "180° 끝에 쳐주는 시간 ms"),
        ("turn360_ms", "turn360", "16500", "360° 회전 시간 ms (양쪽 반대로)"),
        ("kick360_ms", "kick360", "900", "360° 끝에 쳐주는 시간 ms"),
    ]),
    ("360° 출발 방향 찾기 (출발 누르면 먼저 한 바퀴)", [
        ("scan_start", "scan_start", "1", "1 = 출발 때 360° 돌며 정면 측정 → 트인 구간 가운데로 180/90/45° 조각 회전 후 출발, 0 = 바로 출발"),
        ("scan_rt", "scan_rt", "1", "1 = 실시간: 트인 구간이 끝나는 곳에서 멈추고 그 가운데로 되돌아 출발, 0 = 한 바퀴 다 돌고 가운데로"),
        ("scan_confirm", "scan_confirm", "3", "실시간: 트인 구간 뒤 '막힘'이 이 횟수 연속이면 구간이 끝난 것으로 판단 (1~20, 1번 ≈ 0.2초)"),
        ("scan_dir", "scan_dir", "1", "360° 도는 방향: 1 = 시계, -1 = 반시계 (회전값은 회전 실험 칸 그대로, 쳐주기 포함)"),
        ("scan_far_cm", "scan_far", "250", "정면이 이보다 멀거나 안 잡히면 '트임' (30~400cm)"),
        ("arrive_scan", "arr_scan", "1", "1 = 도착(정면 정지) 뒤 360° 돌아 앞쪽에 열린 방향이 있으면 그쪽으로 틀어 1초 전진 후 다시 주행, 없으면 도착"),
        ("arrive_fwd_deg", "arr_fwd", "120", "도착 확인: 정면 기준 ±이 각도 안의 트인 구간만 '앞쪽'으로 봄 (지나온 뒤쪽 제외, 10~180)"),
        ("arrive_max", "arr_max", "3", "도착 확인: 한 주행에서 최대 몇 번까지 (넘으면 그냥 도착, 0~10)"),
        ("scan_skip_ms", "scan_skip", "200", "회전 시작 후 이 시간(ms) 동안의 정면 값은 측정에서 뺌 (모터가 세기 올리는 구간, 0~5000)"),
        ("scan_min_deg", "scan_min", "40", "트인 구간이 이보다 좁으면 믿지 않고 그냥 출발 (10~300°)"),
    ]),
]
KEYS = [k for _, items in SECTIONS for k in items]
HEADER = ("# 모형선 자율주행 설정 — 메모장으로 고치고 저장한 뒤, 프로그램의 '설정 파일 읽기'를 누르거나 다시 켜세요.\n"
          "# 연결되면 보드에 자동으로 보냅니다. 화면에서 '적용'을 누르면 이 파일도 바뀝니다.\n")


def defaults():
    return {field: value for _, field, value, _ in KEYS}


def load(path):
    """Returns (values by screen field, list of problems). Missing file -> defaults, written once."""
    values, problems = defaults(), []
    if not os.path.exists(path):
        save(path, values)
        return values, problems
    by_key = {k: f for k, f, _, _ in KEYS}
    with open(path, encoding="utf-8") as f:
        for n, raw in enumerate(f, 1):
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            if "=" not in line:
                problems.append(f"{n}번째 줄: '이름 = 값' 형식이 아님")
                continue
            key, value = (x.strip() for x in line.split("=", 1))
            if key in by_key:
                try:
                    number = float(value.replace(",", "."))
                except ValueError:
                    problems.append(f"{n}번째 줄 {key}: 숫자가 아님")
                    continue
                if key == "max_us" and number > MAX_US_LIMIT:
                    problems.append(f"max_us {value} → {MAX_US_LIMIT} (보드 한계)")
                    value = str(MAX_US_LIMIT)
                values[by_key[key]] = value
    return values, problems


def save(path, values):
    lines = [HEADER]
    for title, items in SECTIONS:
        lines.append(f"\n# ── {title} ──\n")
        for key, field, default, comment in items:
            lines.append(f"{key} = {values.get(field, default)}    # {comment}\n")
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.writelines(lines)
    os.replace(tmp, path)
