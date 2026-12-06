#!/usr/bin/env bash
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SERVER_PID=""
VITE_PID=""

cleanup() {
    trap - EXIT INT TERM
    [[ -n "$VITE_PID" ]] && kill "$VITE_PID" 2>/dev/null || true
    [[ -n "$SERVER_PID" ]] && kill "$SERVER_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

cd "$ROOT_DIR"

if [[ ! -d node_modules ]]; then
    echo "未发现 node_modules，先安装前端依赖…"
    npm install
fi

echo "启动 Python 接收服务：http://127.0.0.1:8765"
python3 python_control/trajectory_server.py &
SERVER_PID=$!

echo "启动 Web 页面：http://127.0.0.1:3000"
npm run dev -- --host 127.0.0.1 &
VITE_PID=$!

sleep 2
if command -v xdg-open >/dev/null 2>&1; then
    xdg-open http://127.0.0.1:3000 >/dev/null 2>&1 || true
else
    echo "请手动打开：http://127.0.0.1:3000"
fi

echo
echo "页面打开后，点击顶部的“Light 仿真”按钮。"
echo "顶部“控制模式/仿真模式”按钮用于切换控制来源。"
echo "按 Ctrl+C 会同时停止网页和 Python 服务。"
wait "$VITE_PID"
