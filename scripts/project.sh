#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."

case "${1:-help}" in
  routes) PYTHONPATH=src exec python3 -m ship_landing.route_demo ;;
  preprocess) PYTHONPATH=src exec python3 -m ship_landing.preprocessing_demo ;;
  guidance) PYTHONPATH=src exec python3 -m ship_landing.guidance_demo ;;
  dubins) exec bash scripts/compare_heli.sh dubins "${2:-}" ;;
  compare-heli) exec bash scripts/compare_heli.sh ;;
  replay-heli) exec bash scripts/compare_heli.sh replay ;;
  diagnose-heli) exec bash scripts/compare_heli.sh diagnose "${2:?请提供完整闭环的运行目录}" ;;
  lock) exec uv lock ;;
  check) uv lock --check && uv sync --locked --check ;;
  install) exec uv sync --locked ;;
  plan) exec uv run --locked python -m json.tool "${2:-configs/plans/example.json}" ;;
  simulate) shift; exec bash scripts/transition_batch.sh run "$@" ;;
  analyze) shift; exec bash scripts/transition_batch.sh report "$@" ;;
  help|-h|--help) echo '用法: scripts/project.sh {lock|check|install|plan [计划路径]|routes|preprocess|guidance|dubins|compare-heli|replay-heli|diagnose-heli 运行目录|simulate|analyze}' ;;
  *) echo "未知命令：$1" >&2; exit 2 ;;
esac
