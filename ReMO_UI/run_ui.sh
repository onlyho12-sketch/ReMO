#!/usr/bin/env bash
# 파이에서: ./run_ui.sh        시뮬레이션: ./run_ui.sh --sim
cd "$(dirname "$0")" && exec python3 server.py "$@"
