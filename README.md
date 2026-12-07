# 모형선 자율주행 (BOAT_AUTO)

HC-SR04 초음파 5개(왼앞·왼뒤·오앞·오뒤·정면)로 양쪽 벽을 보며 직선 수로를 전진하고, 정면 50cm에서 2초 역회전 후 멈추는 ESP32 모형선입니다. MacBook 프로그램으로 BLE 연결·조종·센서 표시·주행 기록을 합니다.

현재 버전: 펌웨어 **V4.11**, Mac 프로그램 **1.11** (2026-12-07)

## 폴더

| 폴더/파일 | 내용 |
|---|---|
| `firmware/boat_auto/` | ESP32 펌웨어 (Arduino IDE로 이 폴더를 열어 업로드). 배선·동작·PID는 그 안의 README |
| `mac/boat_auto_mac/` | Mac 조종·센서 표시·조이스틱·주행 기록·기록 분석 프로그램 |
| `mac/boat_auto_mac/settings.txt` | 속도·PID·치수 설정. 메모장으로 고치면 연결할 때 보드에 자동 전송 |
| `00_먼저_읽기.txt` | 사용 순서 |
| `01_인수인계_현재상태.txt` | 지금 상태·하드웨어·다음 할 일 |
| `02_변경이력.txt` | 버전별 변경 |
| `참고_V4_이전문서/` | 폰 앱·회전 탐색 시절 문서 |

## 빠른 시작

1. **펌웨어**: Arduino IDE → `firmware/boat_auto/boat_auto.ino` 열기 → 보드 ESP32 Dev Module, 라이브러리 ESP32Servo → 업로드(모터 배터리 분리). 시리얼 115200에서 `# BOAT_AUTO V4.11 ...` 확인.
2. **Mac**: 터미널에서
   ```
   cd mac/boat_auto_mac
   xattr -dr com.apple.quarantine .
   zsh start.command
   ```
   (Tkinter 포함 Python 3 필요. 처음 실행 때 `bleak` 설치, macOS Bluetooth 권한 허용)
3. `BOAT_AUTO 검색 → 연결` → 프로펠러 시험/조이스틱으로 모터 확인 → 수로에 놓고 `출발` (Space = 정지)
4. 주행 기록: `mac/boat_auto_mac/logs/boat_날짜_시간.csv` → `python3 analyze_run.py`로 요약

## 배선 요약

| 센서 | Trig | Echo(1kΩ/2kΩ 분압) |
|---|---:|---:|
| 왼앞 | 16 | 33 |
| 왼뒤 | 17 | 32 |
| 오앞 | 18 | 35 |
| 오뒤 | 19 | 34 |
| 정면 | 21 | 22 |

ESC 신호 왼쪽 GPIO25, 오른쪽 GPIO26. HC-SR04 5V, GND 공통.

## 현재 과제

- 모터가 돌 때 측면 초음파 무응답이 크게 늘어남(정지 4~10% → 주행 40~50%). 센서 전원 분리·콘덴서·배선 정리 필요.
- 좌우 ESC 기종이 달라 같은 명령에도 추력이 다름 → `settings.txt`의 `left_trim_pct`로 맞추는 중.
- 실물 주행 성공 기록은 아직 없음. 호스트 C++/Python 검사는 `firmware/boat_auto/tests/run_all.sh`, `mac/boat_auto_mac/tests/`.
