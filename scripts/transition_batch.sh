#!/usr/bin/env bash
set -euo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
cd "$repo"
export PYTHONPATH="$repo/src${PYTHONPATH:+:$PYTHONPATH}" PYTHONUTF8=1 MPLBACKEND=Agg
python_bin=${PYTHON_BIN:-python3}
if [[ "$(uname -s)" == Linux ]]; then python_bin=${PYTHON_BIN:-/usr/bin/python3}; fi
install_dir=${MATLAB_INSTALL_DIR:-"$HOME/.local/MATLAB/R2024b"}
matlab_bin=${MATLAB_BIN:-$(command -v matlab || true)}
if [[ -z "$matlab_bin" && -x "$install_dir/bin/matlab" ]]; then matlab_bin="$install_dir/bin/matlab"; fi
if [[ -z "$matlab_bin" && -x /usr/local/MATLAB/R2024b/bin/matlab ]]; then matlab_bin=/usr/local/MATLAB/R2024b/bin/matlab; fi
if [[ -z "$matlab_bin" && -x /Applications/MATLAB_R2024b.app/bin/matlab ]]; then matlab_bin=/Applications/MATLAB_R2024b.app/bin/matlab; fi
export MATLAB_BIN="$matlab_bin" TRANSITION_REPO="$repo"
check_python() {
    "$python_bin" -c 'from ship_landing.analysis.transition_report import setup_font; print("中文字体：", setup_font())'
}
check_matlab() {
    [[ -n "$MATLAB_BIN" ]] || { echo '找不到 MATLAB，可执行 deps 安装或设置 MATLAB_BIN。' >&2; return 40; }
    "$MATLAB_BIN" -singleCompThread -batch "addpath(fullfile(getenv('TRANSITION_REPO'),'matlab','interface','batch')); try, transition_dependencies; catch ME, disp(getReport(ME,'extended','hyperlinks','off')); if strcmp(ME.identifier,'batch:MissingProduct'), exit(40); end; exit(1); end"
}
install_ubuntu_packages() {
    local packages missing pkg elevate
    packages=(python3 python3-numpy python3-scipy python3-matplotlib fonts-noto-cjk fontconfig
              curl ca-certificates build-essential unzip procps
              libxt6 libxmu6 libxi6 libxrender1 libgl1 libglu1-mesa libxext6 libnss3 libasound2
              libxrandr2 libxtst6 libxfixes3 libxft2 libxinerama1 libxcomposite1 libxcursor1
              libxdamage1 libxkbcommon-x11-0 libgbm1 libcups2 libgfortran5 "$@")
    missing=()
    for pkg in "${packages[@]}"; do
        [[ "$(dpkg-query -W -f='${db:Status-Status}' "$pkg" 2>/dev/null || true)" == installed ]] || missing+=("$pkg")
    done
    if (( ${#missing[@]} )); then
        elevate=()
        if (( EUID )); then elevate=(sudo); fi
        "${elevate[@]}" apt-get update
        "${elevate[@]}" apt-get install -y --no-install-recommends "${missing[@]}"
    fi
}
# 共享会话先在终端登录，安装/检查 Python 依赖时不能触发 matlab -batch。
shared_action() {
    local action=${1:-help}
    if (( $# )); then shift; fi
    case "$action" in
        deps|check|start|trial|trial48|run) ;;
        *) echo '用法：scripts/transition_batch.sh shared {deps|check|start|trial|trial48|run} [--jobs 并发数] [--out 目录]'
           [[ "$action" == help || "$action" == --help ]]; return ;;
    esac
    local root exe version venv machine
    exe=$(command -v "$matlab_bin") || { echo '请通过 MATLAB_BIN 指定已安装的 MATLAB 可执行文件。' >&2; return 1; }
    root=$("$python_bin" -c 'import pathlib,sys; print(pathlib.Path(sys.argv[1]).resolve().parents[1])' "$exe")
    [[ -r "$root/VersionInfo.xml" ]] || { echo '请将 MATLAB_BIN 指向安装目录的 bin/matlab。' >&2; return 1; }
    export MATLAB_BIN="$exe"
    version=$(sed -n 's:.*<version>\([0-9]*\.[0-9]*\)\..*:\1:p' "$root/VersionInfo.xml")
    [[ "$version" =~ ^[0-9]+\.[0-9]+$ ]] || { echo '无法识别 MATLAB Engine 版本。' >&2; return 1; }
    machine=$(uname -s)
    if [[ "$machine" == Linux ]]; then
        export LD_LIBRARY_PATH="$root/bin/glnxa64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    fi
    venv="${XDG_CACHE_HOME:-$HOME/.cache}/ship-landing/engine-$version"
    if [[ "$action" == deps && "$machine" == Linux ]]; then
        install_ubuntu_packages tmux python3-venv
        if [[ ! -x "$venv/bin/python" ]]; then "$python_bin" -m venv --system-site-packages "$venv"; fi
        # 该环境可读取 Ubuntu 的系统包。固定构建工具，使 setuptools 使用
        # 支持 strip_trailing_zero 的 packaging，并让 Engine 的构建沿用这组版本。
        "$venv/bin/python" -m pip install --only-binary=:all: \
            'setuptools==75.8.2' 'packaging==24.2' 'wheel==0.45.1'
        "$venv/bin/python" -m pip install --no-build-isolation "matlabengine==$version.*"
    fi
    if [[ -x "$venv/bin/python" ]]; then python_bin="$venv/bin/python"; fi
    check_python
    case "$action" in
        deps) "$python_bin" -m ship_landing.simulation.transition_sessions check ;;
        check|start) "$python_bin" -m ship_landing.simulation.transition_sessions "$action" "$@" ;;
        trial|trial48|run) exec "$python_bin" -m ship_landing.simulation.transition_batch "$action" --shared "$@" ;;
    esac
}
case "${1:-help}" in
    shared) shift; shared_action "$@" ;;
    deps)
        if [[ "$(uname -s)" == Linux ]]; then
            install_ubuntu_packages
            code=0
            check_matlab || code=$?
            if (( code != 0 && code != 40 )); then exit "$code"; fi
            if (( code == 40 )); then
                release=R2024b
                if [[ -n "$matlab_bin" ]]; then
                    install_dir=$(dirname "$(dirname "$(readlink -f "$(command -v "$matlab_bin")")")")
                    release=$(sed -n 's/.*<release>\(R[0-9]*[ab]\)<.*/\1/p' "$install_dir/VersionInfo.xml")
                    [[ "$release" =~ ^R[0-9]{4}[ab]$ ]] || { echo '无法识别现有 MATLAB 版本。' >&2; exit 1; }
                fi
                if [[ -d "$install_dir" && ! -w "$install_dir" ]]; then
                    echo "当前用户无权为 $install_dir 添加产品，请由该安装目录的管理员运行 deps。" >&2; exit 1
                fi
                case "$(uname -m)" in x86_64) arch=glnxa64;; *) echo '此安装入口需要 Ubuntu x86-64。' >&2; exit 1;; esac
                tmp_dir=$(mktemp -d)
                trap 'rm -rf "$tmp_dir"' EXIT
                curl -fL --retry 3 "https://www.mathworks.com/mpm/$arch/mpm" -o "$tmp_dir/mpm"
                chmod +x "$tmp_dir/mpm"
                "$tmp_dir/mpm" install --release="$release" --destination="$install_dir" --products MATLAB Simulink Navigation_Toolbox Optimization_Toolbox Control_System_Toolbox Robust_Control_Toolbox
                export MATLAB_BIN="$install_dir/bin/matlab"
                check_matlab
            fi
        else
            check_matlab
        fi
        check_python ;;
    check) check_python; check_matlab ;;
    trial|run|report)
        action=$1; shift
        check_python
        exec "$python_bin" -m ship_landing.simulation.transition_batch "$action" "$@" ;;
    *) echo '用法：scripts/transition_batch.sh {deps|check|trial|run|report|shared} [--jobs 并发数] [--out 运行目录]'
       [[ "${1:-help}" == help || "${1:-}" == --help ]] ;;
esac
