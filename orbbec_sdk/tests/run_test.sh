#!/bin/bash
# Gemini 335 板端一键验证脚本
# 用法: ./run_test.sh [帧数]   默认 30 帧/流
set -u
cd /root/orbbec_sdk || exit 1
export LD_LIBRARY_PATH=/root/orbbec_sdk/lib:${LD_LIBRARY_PATH:-}

echo "=== 1. USB 枚举检查 ==="
if ! lsusb | grep -q "2bc5:0800"; then
    echo "FAIL: Gemini 335 (2bc5:0800) 未枚举。请物理重新插拔 USB3 线后再试。"
    exit 2
fi
lsusb | grep "2bc5:0800"

echo "=== 2. V4L2 节点检查 ==="
if ! ls /dev/video* >/dev/null 2>&1; then
    echo "WARN: /dev/video* 不存在，等待 uvcvideo 绑定..."
    sleep 3
fi
ls /dev/video* 2>/dev/null | head -8

echo "=== 3. SDK 后端配置 ==="
grep -m1 "LinuxUVCBackend" OrbbecSDKConfig.xml

echo "=== 4. 运行测试 ==="
timeout 150 ./tests/test_gemini335 "${1:-30}"
rc=$?
echo "=== test exit code: $rc ==="
exit $rc