#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
export HELI_ROOT="$PWD" PYTHONPATH="$PWD/src"
export HELI_PYTHON="$(command -v python3)"
matlab_bin="${MATLAB_BIN:-matlab}"
if ! command -v "$matlab_bin" >/dev/null && [ -z "${MATLAB_BIN:-}" ]; then
  matlab_bin=/Applications/MATLAB_R2024b.app/bin/matlab
fi
command -v "$matlab_bin" >/dev/null || { echo '找不到 MATLAB；请设置 MATLAB_BIN。' >&2; exit 1; }
export HELI_MODE="${1:-feedback}"
if [ "$HELI_MODE" = diagnose ]; then
  export HELI_BASELINE="$(cd "${2:?需要已有完整闭环的运行目录}" && pwd)"
  results=runs/inner_response
elif [ "$HELI_MODE" = dubins ]; then
  export DUBINS_ENTRY_ATTITUDE="${2:-}"
  results=runs/dubins
elif [ "$HELI_MODE" = replay ]; then
  results=runs/heli_replay
else
  results=runs/heli_comparison
fi
mkdir -p "$results"
export HELI_OUTPUT="$(mktemp -d "$PWD/$results/run_XXXXXXXX")"
echo "本次对比目录：$HELI_OUTPUT"
if [ "$HELI_MODE" = dubins ]; then
  cd "$HELI_OUTPUT"
  "$matlab_bin" -singleCompThread -batch "addpath(fullfile(getenv('HELI_ROOT'),'matlab','interface')); run_dubins_cases(pwd,getenv('DUBINS_ENTRY_ATTITUDE'))" > matlab.log 2>&1 || { tail -40 matlab.log >&2; exit 1; }
  cat summary.csv actions.csv
  exit 0
fi
if [ "$HELI_MODE" = diagnose ]; then
  "$HELI_PYTHON" -m ship_landing.analysis.inner_response prepare "$HELI_BASELINE" "$HELI_OUTPUT"
elif [ "$HELI_MODE" = replay ]; then
  "$HELI_PYTHON" -m ship_landing.load_replay prepare "$HELI_OUTPUT"
else
  "$HELI_PYTHON" -m ship_landing.guidance_demo
fi
cd "$HELI_OUTPUT"
"$matlab_bin" -batch "addpath(fullfile(getenv('HELI_ROOT'),'matlab','interface')); run_heli_comparison(getenv('HELI_ROOT'),getenv('HELI_OUTPUT'),~strcmp(getenv('HELI_MODE'),'feedback'),strcmp(getenv('HELI_MODE'),'diagnose'))" > matlab.log 2>&1 || { tail -60 matlab.log >&2; exit 1; }
if [ "$HELI_MODE" = diagnose ]; then
  exec "$HELI_PYTHON" -m ship_landing.analysis.inner_response report "$HELI_BASELINE" "$HELI_OUTPUT"
fi
if [ "$HELI_MODE" = replay ]; then
  exec "$HELI_PYTHON" -m ship_landing.load_replay report "$HELI_OUTPUT"
fi
"$HELI_PYTHON" -m ship_landing.formal_comparison "$HELI_ROOT" "$HELI_OUTPUT"
