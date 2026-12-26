#!/usr/bin/env bash
# 到達性検証を最初から最後まで実行する。初回だけ、公式モデルとPythonパッケージを取得する。
set -euo pipefail
cd "$(dirname "$0")"

fetch() { # 名前 URL コミット パス
  local dir="third_party/$1"
  if [ "$(git -C "$dir" rev-parse HEAD 2>/dev/null || true)" = "$3" ] && [ -d "$dir/$4" ] \
     && [ "$(git -C "$dir" rev-parse --show-toplevel)" = "$PWD/$dir" ]; then return; fi
  rm -rf "$dir"; mkdir -p "$dir"
  git -C "$dir" init -q
  git -C "$dir" fetch -q --depth 1 "$2" "$3"
  git -C "$dir" checkout -q FETCH_HEAD
}
# デンソーウェーブ公式。コミットを固定し、このリポジトリには同梱しない(グリッパ側はGPL)。
fetch denso_robot_ros2   https://github.com/DENSORobot/denso_robot_ros2   2805694999b0375861e632426b5abc484d9a9936 denso_robot_descriptions
fetch denso_cobotta_ros  https://github.com/DENSORobot/denso_cobotta_ros  f48927218ec76e8300cbdd21cfa81aeb8238fa14 denso_cobotta_descriptions

if ! cmp -s requirements.txt .venv/installed.txt; then
  python3 -m venv .venv
  .venv/bin/pip install -q --disable-pip-version-check -r requirements.txt
  cp requirements.txt .venv/installed.txt
fi

.venv/bin/python -W ignore -m unittest discover -s reachability -p 'test_*.py'
.venv/bin/python reachability/analyze.py "$@"
.venv/bin/python reachability/gripping.py
