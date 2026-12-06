# gemini335-gesture

Orbbec Gemini 335 + RDK S600 手势检测项目。

## 目录结构

```
gemini335-gesture/
├── start.sh                启动手势栈（grabber -> gesture_server）
├── gesture_server.py       手势服务：MJPEG 推流 + 21 点骨骼叠加 + 底部语音字幕
├── asr_worker.py           常驻 ASR 线程：DJI Mic -> 16k -> asr.hbm -> 中文文本
├── orbbec_sdk/             Orbbec SDK（lib/ 与 tests/，RUNPATH 已指向本项目 lib）
├── gestures/
│   ├── stop.sh             安全关闭手势栈
│   ├── v0.1/               v0.1 baseline（存档 + rollback.sh）
│   ├── v0.2/               v0.2 baseline：v0.1 + 语音字幕（BPU asr.hbm）
│   ├── v0.3/               v0.3 baseline：paraformer + P0/P1/P2（当前正式基线）
│   └── phase1/             Phase 1 产物（tflite -> ONNX 转换 + 报告）
├── gemini_test/            早期取流测试脚本
├── media/                  录制视频与快照
├── logs/                   grabber.log / gesture_server.log
├── wheels/                 离线 pip wheel 包
└── installers/             SDK 安装包
```

## 常用命令

```bash
start-gesture                # 启动（等价 ./start.sh）
start-gesture --force        # 强制重启
stop-gesture                 # 安全关闭，释放 8080 与 /dev/shm
stop-gesture --keep-camera   # 只关网页服务，保留相机取流
stop-gesture --dry-run       # 只看会关闭哪些进程

bash gestures/v0.3/rollback.sh   # 回滚到 v0.3（当前基线）并重启
bash gestures/v0.2/rollback.sh   # 回滚到 v0.2 并重启
bash gestures/v0.1/rollback.sh   # 回滚到 v0.1 并重启
```

访问：`http://192.168.127.10:8080/`　语音状态：`/asr`　电机状态：`/motors`

电机面板：右上角叠加每个电机的角度 / 电压 / 温度 / 电流（飞特 HD1910M，
`/dev/ttyACM0` @ 1,000,000，默认 ID 1~6，可用 `MOTOR_IDS` / `MOTOR_PORT` 覆盖）。
只读采集，不发写指令；串口异常只影响面板，不影响手势与语音链路。

语音字幕：对着 DJI Mic 说话，画面底部 3~4s 内出中文。静音不产生字幕（能量门限 `SILENCE_RMS=0.012`，环境噪声大时上调）。

## 说明

- 脚本路径均按自身位置推导，整个目录搬走不用改脚本。
- `sdk_shm_grabber` 的 RUNPATH 已由 patchelf 指向 `orbbec_sdk/lib`；若重新编译或用 rollback 覆盖二进制，需重新设置。
- 板端无默认路由，外网不通；pip 依赖走 `wheels/` 离线安装。