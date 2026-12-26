#!/usr/bin/env bash
# 到達性検証を最初から最後まで実行する。
set -euo pipefail
cd "$(dirname "$0")"

./setup.sh
.venv/bin/python reachability/finger.py
.venv/bin/python -W ignore -m unittest discover -s reachability -p 'test_*.py'
.venv/bin/python reachability/analyze.py "$@"
.venv/bin/python reachability/gripping.py
