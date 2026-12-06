# Light Arm Studio — 网页版可视化控制 Demo

基于 `light_urdf/robot.urdf` 与其 STL 网格生成的交互式 3D 控制演示。

## 打开

双击 `viewer.html` 即可。**不需要本地服务器，也不需要联网**：
three.js 已随仓库本地提供，URDF 与全部 STL 已压缩内嵌在 `robot_data.js` 中。

也可以双击 `open_viewer.bat`。

需要支持 Compression Streams 的浏览器（Chrome / Edge 80+、Safari 16.4+）。

## 能做什么

- **3D 视图**：拖拽旋转、滚轮缩放、双击复位；`Iso / Front / Top` 预设视角。
- **关节控制**：J1–J5 五个手臂关节滑杆，实时显示角度与末端工具点（TCP）坐标（cm）。
- **夹爪**：一个滑杆联动 J6/J7 两个镜像手指，另有 Close / Half / Open 快捷按钮。
- **姿态预设**：Ready、Reach、Tuck、Wave，以及 `Home all` 一键回零。
- **演示循环**：一段自动的取放循环，可随时暂停；手动拖滑杆会自动退出演示。
- **关节轴显示**：`Axes` 开关显示各关节轴与编号。
- **深色 / 浅色主题**：右上角切换并记忆。

## 文件

| 文件 | 用途 |
| --- | --- |
| `viewer.html` | 入口页面（本地离线版） |
| `viewer.js` | URDF 解析、运动学、3D 场景与交互逻辑 |
| `robot_data.js` | 由 URDF + STL 生成的内嵌数据（gzip + base64） |
| `vendor/three.min.js` | three.js r147（MIT） |
| `vendor/OrbitControls.js` | three.js r147 OrbitControls |
| `build_assets.js` | 重新生成 `robot_data.js` |
| `make_artifact_page.js` | 生成可分享的单文件版本 `artifact_page.html` |

## 模型说明

- `robot.urdf`：9 个 link（含一个固定的 `camera` link）、8 个 joint；
  5 个手臂旋转关节 + 2 个夹爪手指关节 + 1 个固定相机安装关节。
- 8 个 STL 网格，共 227,717 个三角面；单位为米，Z 轴向上。
- URDF 未定义材质/颜色，页面中的配色由 `viewer.js` 按 link 指定。

## 修改模型后重新生成

```bash
cd light_urdf/web
node build_assets.js
```

然后刷新 `viewer.html` 即可。

## 分享版（单文件）

```bash
node make_artifact_page.js
```

生成的 `artifact_page.html` 把页面逻辑与机器人数据全部内联，只从 jsDelivr
加载固定版本的 three.js / OrbitControls，适合直接托管或作为 Artifact 发布。
