"""settings.txt — 메모장(텍스트 편집기)으로 고치는 설정 파일.

형식: 한 줄에 `이름 = 값`. `#` 뒤는 설명. 모르는 이름은 무시한다.
프로그램은 시작할 때 이 파일을 읽어 화면 칸을 채우고, 보드에 연결되면 자동으로 보낸다.
화면에서 '적용'을 누르면 그 값이 이 파일에 다시 저장된다.
"""
import os

KEYS = [  # (key, screen field, default, comment)
    ("canal_cm", "canal", "284", "수로 폭 cm (양옆 1.3m + 센서 폭 24cm = 284)"),
    ("stop_cm", "stop", "50", "정면 이 거리 안이면 2초 역회전 후 정지 (cm)"),
    ("base_l_cm", "base_l", "10", "왼쪽 앞뒤 센서 간격 cm"),
    ("base_r_cm", "base_r", "10", "오른쪽 앞뒤 센서 간격 cm"),
    ("span_cm", "span", "24", "좌우 센서 앞면 사이 폭 cm"),
    ("kp", "kp", "168", "P 게인 us/m (중앙 편차)"),
    ("ki", "ki", "90", "I 게인 us/(m*s)"),
    ("kd", "kd", "150", "D 게인 us/rad (진행각)"),
    ("deadband_us", "dead", "60", "ESC 데드존 us: 1500±이 값까지는 안 돈다고 봄 (20~150)"),
    ("straight_us", "straight", "1580", "직진 명령 us (1500+데드존+11 이상)"),
    ("max_us", "max", "1590", "전진 상한 us (최대 1710)"),
    ("left_trim_pct", "trim", "0", "왼쪽 모터 출력 보정 % (-20~20, +면 왼쪽을 더 세게 → 오른쪽으로 돎)"),
    ("start_straight_ms", "straight_ms", "3000", "출발 후 조향 없이 좌우 같은 출력으로 직진하는 시간 ms (0~240000)"),
    ("min_filter", "minf", "0", "1이면 측면 센서마다 최근 0.45초 안 유효값 2개 중 작은 값 사용 (기본 0, 물에서 비교용)"),
]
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
                    float(value.replace(",", "."))
                except ValueError:
                    problems.append(f"{n}번째 줄 {key}: 숫자가 아님")
                    continue
                values[by_key[key]] = value
    return values, problems


def save(path, values):
    lines = [HEADER]
    for key, field, default, comment in KEYS:
        lines.append(f"{key} = {values.get(field, default)}    # {comment}\n")
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.writelines(lines)
    os.replace(tmp, path)
