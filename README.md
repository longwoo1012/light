# 老灯

基于 **RDK S600 + Orbbec Gemini 335** 的视觉交互装置：实时手势识别与骨骼叠加、语音识别字幕、语音唤醒控制，以及通过飞特（Feetech）HD1910M 舵机驱动的一只机械夹爪。

一句话：**看得见（相机 + 骨骼）、听得懂（麦克风 + ASR）、动得了（电机 + 夹爪）**。

![Light Arm Studio 三维机械臂页面](docs/images/lightarmstudio.png)

*Light Arm Studio：三维模型 + 实时关节角回显 + 滑块控制（`http://<板卡IP>:8080/arm/`）*

---

## 硬件构成

| 部件 | 型号 / 规格 | 连接方式 |
|---|---|---|
| 主控 | RDK S600（BPU 560 TOPS） | — |
| 相机 | Orbbec Gemini 335 | USB，经共享内存 `/dev/shm/orbbec_frame` 供帧 |
| 麦克风 | DJI Wireless Mic Rx（UAC 声卡） | USB，ALSA card 1，48 kHz 立体声 |
| 舵机 | 飞特 HD1910M × 6 | `/dev/ttyACM0` @ 1,000,000 bps，ID 1~6 |
| 夹爪 | 挂在 6 号舵机上 | 张开 2021 counts ≈ 177.6°，夹紧 1593 counts ≈ 140.0° |

---

## 功能总览

| 功能 | 状态 | 入口 |
|---|---|---|
| 手势识别 + 21 点骨骼叠加 | 已上线 | 网页 `/` |
| 手势驱动夹爪（张开手掌 / 握拳） | 已上线 | 自动 |
| 六路电机状态遥测面板 | 已上线 | 画面右上角 / `/motors` |
| 语音识别字幕（paraformer） | 已上线 | 画面底部 / `/asr` |
| 语音动作模式（唤醒 + 指令控夹爪） | 已上线 | `/voice` |
| MJPEG 推流 / 单帧快照 / 统计接口 | 已上线 | `/stream` `/snapshot` `/stats` |
| 关节运动 MoveJ（七段插值，五轴同步） | 已上线 | `/arm_ctrl/movej` `/arm_ctrl/move` |
| 任务编排（多段 MoveJ + 夹爪 + 停留） | 已上线 | `/arm_ctrl/tasks` `/arm_ctrl/task` |
| 多轴同步下发（100 Hz 广播同步写） | 已上线 | `/arm_ctrl/state` 的 `link` 字段 |

---

## 一、手势识别与骨骼叠加

### 实时画面与 HUD 叠加

![实时画面与 HUD 叠加](docs/images/live_hud.jpg)

*`/stream`（MJPEG，30 fps）与 `/snapshot` 输出的同一帧，1280×720，三层信息叠加在一起*

- **左上角性能条**：`infer .. | render .. | grab .. fps` → `hands .. | latency .. ms` → `gesture <手势名>`，三行分别对应推理、渲染、抓流三条独立线程
- **右上角电机面板**：`MOTORS 6/6` 标题 + M1–M6 每行「角度 / 电压 / 温度 / 电流」；温度 ≥60 ℃ 或电压 <4.5 V 时整行转橙色告警
- **夹爪与语音状态**：夹爪使能时面板底部多一行 `GRIP OPEN / CLOSE / IDLE`（带目标角），语音动作模式激活时追加 `| VOICE <剩余秒>`
- **画面中央**：21 点手部骨骼连线 + 手势中文名，骨骼做 EMA 平滑，推理掉帧也不影响 30 fps 显示
- **画面底部**：ASR 识别字幕条，超时后按存活时间线性淡出，不会突然消失

- **三线程解耦架构**，推理再慢也不拖累画面：
  - `reader`：从共享内存读帧 → 720p 解码（显示）+ 640×360 缩帧（推理）
  - `inference`：MediaPipe Hands lite（`complexity=0`）后台尽力追帧
  - `render`：独立 30 fps 渲染编码，骨骼做 EMA 平滑
- **21 点几何判据**（`gesture_rules.py`，纯规则、不训练模型）：
  - 伸直判定用「关节夹角 + 指尖相对腕部远近」双条件，手旋转不误判
  - 所有距离除以掌长（腕 0 → 中指根 9），手离远靠近不影响判定
  - 判据参数：手指伸直 155°、拇指伸直 150°、捏合比 0.28
- **可识别手势**：`open_palm` 张开手掌、`fist` 握拳、`v_sign` 剪刀手、`point` 食指、`ok` OK
- 画面叠加：21 点骨骼连线 + 手势中文名 + 角度/误差 + 电机与语音状态

## 二、手势驱动夹爪

- 映射关系（`gripper.py`）：
  - `open_palm` → 张开（2021 counts，≈177.6°）
  - `fist` → 夹紧（1593 counts，≈140.0°）
  - 其它手势 / 无手 → 松开扭矩（不主动回位，不憋电机）
- 写入经过 `motor_monitor` 的串口线程队列统一执行，**不另开串口、不抢总线**
- 参数全部可在 `gripper_config.json` 调整，也可运行时通过 HTTP 改：
  - `hold_sec 0.35`：到位后保持扭矩的时间
  - `idle_release_sec 0.6`：空闲多久释放扭矩
  - `min_interval 0.3`：两条指令最小间隔
  - `speed 300` / `acc 20` / `torque_limit 500`

## 三、电机状态遥测面板

- 六路飞特 HD1910M **只读**采集，不发任何写指令，不改变扭矩与目标位置
- 寄存器映射（SCS/STS 协议，实测校准）：
  `40` 扭矩使能、`56` 当前角度、`58` 当前速度、`60` 负载、`62` 电压、`63` 温度、`69` 电流
- 电流换算：`幅值 = (raw & 0x7FFF) × 6.5 mA`，bit15 为方向/状态位
- 画面右上角逐电机叠加角度 / 电压 / 温度 / 电流
- 串口异常或电机离线时线程继续运行，**只影响面板，不影响手势与语音链路**

## 四、语音识别字幕

- 常驻 ASR 线程（`asr_worker.py`），麦克风 → 16 kHz 单声道 → 中文文本
- **双引擎**，用 `ASR_ENGINE` 切换：
  - `paraformer`（默认，CPU，`/opt/models/paraformer-zh`）
  - `hbm`（BPU，`/opt/hobot/model/s600/basic/asr.hbm`）
- 模型只加载一次常驻复用，避免每段重复初始化
- 拼接层优化（P1）：
  - 3 s 窗口 / 1.5 s 步进，相邻窗口重叠一半，句子跨窗不被硬切
  - 新旧结果做「最长后缀-前缀」匹配，裁掉重叠区
  - 模型自重复折叠（如「延迟有多少延迟有多少」压成一次）
  - 连续静音超阈值视为一句说完，清空上下文
- 渲染层（P2）：字幕淡出、按停顿折行
- 抗噪：自适应底噪 + 能量门限（`SILENCE_RMS=0.012`），静音不出幻觉字幕

## 五、语音动作模式

唤醒后进入 15 秒动作模式，模式内用语音控制 6 号夹爪。

| 语音 | 效果 |
|---|---|
| `老灯老灯` | 唤醒，进入动作模式（15 s 无指令自动退出并松扭矩） |
| `打开夹爪` / `张口爪子` 等 | 张开 177.6° |
| `夹爪关闭` / `夹紧` 等 | 夹紧 140.0° |
| `生气` | 执行 `angry` 任务（→ `home_waypoint1` → `task_angry`） |
| `开心` | 执行 `go_home` 任务（→ `task_grasp_waypoint1` → `home_waypoint1` → `home`） |
| `抓取` / `抓去` | 执行 `grasp_home` 任务：先张开夹爪 → 抓取 → 自动回 `home` |
| `礼物` / `里物` | 同上（同义关键词，等价于「抓取」） |
| `退出动作` | 立即退出并释放扭矩 |

匹配机制（`voice_cmd.py`）：

- **拼音级容错**：内置同音映射（夹/家/加、爪/抓/找、张/长/章 …），ASR 把「夹爪」转成「家长」「家装」也能命中
- 长指令用「字面相似度 + 拼音相似度」取大者，并要求至少命中 3 个音节
- 短指令（`生气` / `开心` / `抓取` / `礼物` 等）用拼音归一后的**连续子串**匹配，不做模糊扩展，避免日常口语误触发
- 指令只在动作模式内生效；动作模式超时或退出后，夹爪交回手势控制

## 六、HTTP 接口

服务监听 `8080`，浏览器打开 `http://<板卡IP>:8080/`。

| 端点 | 说明 |
|---|---|
| `/` | 网页（MJPEG 画面 + 骨骼 + 字幕 + 电机面板） |
| `/stream` | MJPEG 视频流 |
| `/snapshot` | 单帧 JPEG |
| `/stats` | 渲染/推理统计 + 电机在线数 |
| `/gestures` | 当前手部与手势 JSON |
| `/asr` | ASR 状态：文本、raw、rms、infer_ms、调试门限 |
| `/motors` | 六路电机遥测 JSON |
| `/gripper` | 夹爪状态与配置 |
| `/gripper/flip` | 张开/夹紧方向一键互换（写回配置） |
| `/gripper/set?open=2021&close=1593&enabled=1&speed=300&limit=500` | 运行期改夹爪参数 |
| `/voice` | 语音动作模式状态 |
| `/voice/say?text=老灯老灯` | 注入文本走一遍匹配链路（调试用，会真实驱动电机） |
| `/joints` | 关节角度 + 六路电机实时值（J1–J5、J6/J7 夹爪） |
| `/arm/` | Light Arm Studio 三维网页（`light_urdf/web/`） |
| `/arm_ctrl/state` | 关节控制状态：使能位、运动中关节、目标角、下发点数 + `task`（任务进度）+ `link`（下发链路指标） |
| `/arm_ctrl/enable` | POST `{"ids":[1,2,3,4,5],"on":true}` 使能/去使能 |
| `/arm_ctrl/move` | POST `{"joint":"Joint_1","deg":30}` 七段插值运动到目标角 |
| `/arm_ctrl/movej` | POST `{"name":"home"}` 或 `{"targets":{...}}`，五轴同步 MoveJ 到命名位姿 |
| `/arm_ctrl/home` | GET 列出已记录位姿；POST `{"name":"home"}` 把当前姿态记录为位姿 |
| `/arm_ctrl/tasks` | GET 任务定义 + 当前任务状态（`state`） |
| `/arm_ctrl/task` | POST `{"name":"grasp"}` 执行任务；加 `"dry_run":true` 只做预演不下发 |
| `/arm_ctrl/probe` | POST `{"id":2}` 读单个电机参数 |
| `/arm_ctrl/stop` | POST，停止当前运动 / 中止任务 |

---

## 七、Light Arm Studio（三维可视化 + 关节控制）

- **入口**：`http://<板卡IP>:8080/arm/`，three.js 在本地渲染 `light_urdf/robot.urdf`（8 个 STL、228k 三角面），不依赖外网
- **实时关节回显**：页面轮询 `/api/joints`（≈1.3 Hz），J1–J5 与夹爪 J6/J7 跟随真机角度，右侧同步显示 M1–M6 的角度 / 电流 / 温度
- **关节映射**：`joint_map.json` 定义 URDF 关节 ↔ 电机寄存器，`joint_deg = (pos_raw - offset) * scale * sign`，夹爪按实测行程（闭合 1593 / 张开 2021）单独标定
- **关节控制模式**（面板上的「开启」）：
  - 拖动 J1–J5 滑块只改预览，**松开滑块**才下发目标角，避免拖动过程狂刷串口
  - 服务端 `arm_ctrl.py` 用**七段插值**（加加速度受限）规划轨迹，每约 10 ms 下发一个中间点；实测 3° 行程约 56 个点、0.55 s
  - 固定参数：`mode 0`（位置伺服）、`acc 50`（≈440°/s²）、`speed 50`（≈4.4°/s）、`torque_limit 100`（≈10% 额定力矩）
  - 「全部使能 / 全部去使能 / 停止」按钮；控制模式开启时，即使实时连接保持，滑块也不会被锁定
  - 未使能时下发运动指令会自动先给该关节写参数并开扭矩

---

## 八、任务编排与多轴同步下发

### 命名位姿与任务

- **位姿文件**：`<name>.json`（`home`、`home_waypoint1`、`task_angry`、`task_grasp_waypoint1`、`task_pregrasp`、`task_grasp`），记录五轴关节角、`raw` 计数与夹爪状态
- **任务定义**：`tasks.json`，步骤可以写字符串，也可以写 `{"pose": 位姿名, "dwell": 停留秒数, "gripper": open|close|auto}`
- **纯夹爪步骤**：写成 `{"gripper": "open", "dwell": 0.3}`（不含 `pose`）时只下发夹爪动作、不移动，用于任务开头先张开；预演与进度里显示为 `gripper:open`
- **MoveJ**：起点取**执行时电机的实际角度**（不是上一段的规划终点），五轴用同一条七段插值曲线同步运动到目标
- **内置任务**：

| 任务 | 链路 |
|---|---|
| `angry` | 当前 → `home_waypoint1` → `task_angry` |
| `go_home` | 当前 → `task_grasp_waypoint1` → `home_waypoint1` → `home` |
| `grasp` | `gripper:open`（先张开 0.3 s）→ `home` → `home_waypoint1` → `task_grasp_waypoint1` → `task_pregrasp`（张开、停 1 s）→ `task_grasp`（夹紧） |
| `grasp_home` | `gripper:open` → 同 `grasp` 五段 → 接着 `task_grasp_waypoint1` → `home_waypoint1` → `home`（抓取与回位同一工作流，夹爪全程保持夹紧） |

- **夹爪与任务**：任务期间手势被锁住（`gripper.set_task_lock`），不会把夹住的东西放掉；任务来源的夹爪姿态与语音一样**保持扭矩**，不会被「无手势超时」松掉
- **细节**：目标位移为 0 的段自动跳过 MoveJ；每段结束后清空指令队列并重钉一次精确终点，避免残留旧目标点造成过冲回落
- **预演**：`POST /arm_ctrl/task {"name":"grasp","dry_run":true}` 只算每段行程、点数、耗时与是否超单步限幅，不下发任何指令

### 下发链路（多轴同步）

| 项目 | 实现 |
|---|---|
| 下发方式 | `INST_SYNC_WRITE` 广播，5 个关节的目标位置在**同一帧**送达，电机同节拍更新 |
| 命令通道 | 200 Hz 排空写指令队列，不再被 10 Hz 的状态轮询挤掉 |
| 采样对齐 | 轨迹点对齐到采样时刻，不累积 `sleep` 抖动 |
| 规划频率 | 100 Hz（`SAMPLE_DT = 10 ms`） |

实测（`/arm_ctrl/state` 的 `link` 字段，两段真实运动）：

```
movej home_waypoint1  实测 1.34 s / 计划 1.30 s
  batches=131  avg_gap=10.01 ms  max_gap=13.02 ms  hz=99.9  servos=5  queue_max=0
movej home            实测 1.14 s / 计划 1.13 s
  batches=114  avg_gap=10.01 ms  max_gap=14.32 ms  hz=99.9  servos=5  queue_max=0
```

改之前每 100 ms 才下发一批，且 5 个关节逐个串行写并等回执 —— 这就是「不同步 / 不实时」的来源。

---

## 目录结构

```
gemini335-gesture/
├── start.sh                启动手势栈（grabber → gesture_server）
├── gesture_server.py       主服务：三线程推流 + 骨骼叠加 + 字幕 + 全部 HTTP 端点
├── gesture_rules.py        21 点手势几何判据（纯规则）
├── asr_worker.py           常驻 ASR：DJI Mic → 16k → paraformer / asr.hbm → 文本
├── motor_monitor.py        飞特 HD1910M 六路遥测 + 串口写队列（广播同步写 + 200 Hz 命令通道 + 链路指标）
├── gripper.py              手势/语音 → 夹爪（含扭矩保持与空闲释放）
├── voice_cmd.py            语音动作模式：唤醒词、指令匹配、拼音容错
├── gripper_config.json     夹爪角度/速度/扭矩配置
├── arm_ctrl.py             关节运动：七段插值规划 + 使能/去使能 + HTTP 控制
├── joint_map.json          URDF 关节 ↔ 电机寄存器映射（sign / offset / clamp）
├── tasks.json              任务定义（angry / go_home / grasp）
├── home.json 等            命名位姿记录（关节角 + raw 计数 + 夹爪状态）
├── gripper_config.json     夹爪角度/速度/扭矩配置
├── light_urdf/             URDF 模型与 Light Arm Studio 网页（web/）
├── orbbec_sdk/             Orbbec SDK（lib/ 与 tests/，RUNPATH 已指向本项目 lib）
├── gestures/
│   ├── stop.sh             安全关闭手势栈
│   ├── v0.1/ … v0.3/       历史基线存档 + rollback.sh
│   └── phase1/             早期 tflite → ONNX 转换产物
├── gemini_test/            早期取流测试脚本
├── docs/                   P0 / P1P2 验收记录
├── media/                  录制视频与快照
├── logs/                   grabber.log / gesture_server.log
├── wheels/                 离线 pip wheel 包
└── installers/             SDK 安装包
```

---

## 快速开始

```bash
./start.sh                 # 启动（等价于 start-gesture）
./start.sh --force         # 已有进程时先关闭再重启
./gestures/stop.sh         # 安全关闭，释放 8080 与 /dev/shm
./gestures/stop.sh --keep-camera   # 只关网页服务，保留相机取流
./gestures/stop.sh --dry-run       # 只看会关闭哪些进程
```

启动后访问 `http://192.168.127.10:8080/`。

回滚到历史基线：

```bash
bash gestures/v0.3/rollback.sh
bash gestures/v0.2/rollback.sh
bash gestures/v0.1/rollback.sh
```

---

## 环境变量

| 变量 | 默认值 | 作用 |
|---|---|---|
| `ASR_ENGINE` | `paraformer` | `paraformer`（CPU）或 `hbm`（BPU） |
| `ASR_PARA_DIR` | `/opt/models/paraformer-zh` | paraformer 模型目录 |
| `MOTOR_PORT` | `/dev/ttyACM0` | 舵机串口 |
| `MOTOR_BAUD` | `1000000` | 串口波特率 |
| `MOTOR_IDS` | `1,2,3,4,5,6` | 轮询的电机 ID 列表 |
| `GRIPPER_ID` | `6` | 夹爪所用电机 ID |
| `VOICE_ACTION_TIMEOUT` | `15` | 动作模式空闲超时（秒） |
| `VOICE_CMD_COOLDOWN` | `1.2` | 语音指令最小间隔（秒） |

---

## 版本演进

| 版本 | 内容 |
|---|---|
| v0.1 | 相机取流 + 手势识别 + 骨骼叠加 |
| v0.2 | 加入语音识别字幕（BPU `asr.hbm`） |
| v0.3 | 换 paraformer + P0/P1/P2 优化（拼接对齐、字幕淡出、抗噪） |
| v0.4 | 电机遥测面板 + 手势驱动夹爪（张开手掌 / 握拳） |
| v0.5 | 语音动作模式 + Light Arm Studio 三维可视化 + 实时关节回显 + 关节控制模式（七段插值，mode 0） |
| v0.6 | MoveJ + 命名位姿 + 任务编排（angry / go_home / grasp，含夹爪开合与停留）+ 多轴同步下发（100 Hz 广播同步写） |
| v0.7 | 语音「抓取 / 礼物」接入 `grasp_home`（抓取后自动回 home）；任务支持纯夹爪步骤，`grasp` / `grasp_home` 执行前统一先张开夹爪 |

---

## 已知限制

- 动作模式 15 秒无指令自动退出；退出后夹爪交回手势控制（语音/任务下发的姿态在任务或语音保持期内不被手势改写）
- 短指令 `生气` / `开心` 是子串匹配，「我现在很开心」这类句子在动作模式内也会触发
- 语音识别依赖麦克风电平：若 `Mic Capture Switch` 被静音（ALSA `numid=2`），ASR 会在底噪上产生幻觉文本；排查用 `amixer -c 1 contents`，恢复用 `amixer -c 1 cset numid=2 1`
- 板端无默认路由时外网不通；pip 依赖走 `wheels/` 离线安装，GitHub 推送需经本机中转
- `sdk_shm_grabber` 的 RUNPATH 由 patchelf 指向 `orbbec_sdk/lib`；重新编译或用 rollback 覆盖二进制后需重新设置
- 所有脚本按自身位置推导路径，整个目录搬走无需改脚本
- 关节控制参数固定为 `mode 0` / `acc 50` / `speed 50` / `torque_limit 300`；mode 0 下 1 号关节回位停偏约 0.7°，疑似力矩或机械间隙，尚未定论
- 到位精度受保持力矩限制：实测 `angry` / `go_home` / `grasp_home` 收尾时 J1、J3 残留 2–3.7° 下垂（记录点 vs 实测），属重力沉降，不是轨迹误差
- 伺服内部 `speed 50` / `acc 50` 限速会让跟随略微滞后：J4 在停止瞬间与目标差约 4°，之后收敛（轨迹本身已限速，可放宽该寄存器换取更紧的跟随）
