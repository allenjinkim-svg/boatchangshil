#!/bin/zsh
# 더블클릭 실행: 처음 한 번 가상환경을 만들고 bleak을 설치한다.
set -e
cd -- "$(dirname -- "$0")"
trap 'if [ "$?" -ne 0 ]; then printf "\n실행 오류가 났습니다. 위 메시지를 확인하세요.\n"; read "?Enter를 누르면 닫습니다."; fi' EXIT
if ! python3 -c 'import tkinter' >/dev/null 2>&1; then
  printf 'Tkinter가 포함된 Python 3가 필요합니다.\n'
  printf ' - python.org 설치판(권장), 또는 Homebrew면: brew install python-tk\n'
  exit 1
fi
if [ ! -x .venv/bin/python ]; then
  python3 -m venv .venv
fi
if ! .venv/bin/python -c 'import bleak' >/dev/null 2>&1; then
  .venv/bin/python -m pip install -r requirements.txt
fi
.venv/bin/python boat_auto_mac.py
