#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."

case "${1:-help}" in
  routes) PYTHONPATH=src exec python3 -m ship_landing.route_demo ;;
  preprocess) PYTHONPATH=src exec python3 -m ship_landing.preprocessing_demo ;;
  guidance) PYTHONPATH=src exec python3 -m ship_landing.guidance_demo ;;
  lock) exec uv lock ;;
  check) uv lock --check && uv sync --locked --check ;;
  install) exec uv sync --locked ;;
  plan) exec uv run --locked python -m json.tool "${2:-configs/plans/example.json}" ;;
  simulate|analyze) printf '%s\n' "${1}: 仅预留入口，尚未实现。" >&2; exit 2 ;;
  help|-h|--help) echo '用法: scripts/project.sh {lock|check|install|plan [计划路径]|routes|preprocess|guidance|simulate|analyze}' ;;
  *) echo "未知命令：$1" >&2; exit 2 ;;
esac
