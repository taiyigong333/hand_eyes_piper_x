# Piper X 双相机手眼标定

支持右从臂腕部 D405 和工位主视角 D435i。同一固定板姿态下采两路数据，输出以米为单位的 4×4 齐次变换。矩阵 `T_A_B` 将 B 坐标中的点变换到 A，Cam 表示 RealSense 彩色光学坐标系。

| 模式 | 标定板安装 | 默认彩色流 | 外参 |
| --- | --- | --- | --- |
| `wrist` | 牢固固定到工位，采集全程保持不动 | D405，1280×720，15 fps | `T_flange_cam_wrist` |
| `front` | 沿用 D405 阶段固定在工位上的板，保持位置和朝向 | D435i，1920×1080，15 fps | `T_base_cam_front` |

相机按设备序列号开启原生彩色流。一轮只开启所需相机，保留原始分辨率的无损 PNG 和同一硬件流报告的内参、畸变及帧号。实物板沿用 [旧仓库的 150 个 ArUco 标记映射](https://github.com/taiyigong333/hand_eye_2_moniter/blob/main/assets/boards/aruco_id_map_new.json)。用尺量标记边长与跨多个格子的距离，按实际值填写。板面要平，视野应覆盖尽量多标记，避开反光。D405 的标定板应处在该镜头清晰对焦的距离。

## 工位准备

```bash
ssh piperx
cd /home/cv/gcj/new/projectt/hand_eye
/usr/bin/python3 -m venv --without-pip .venv
~/.local/bin/uv pip install --python .venv/bin/python -r requirements.txt \
  /home/cv/gcj/new/projectt/data_collect/code/third_party/pyAgxArm
.venv/bin/python -m handeye probe wrist
.venv/bin/python -m handeye probe front
```

在 `config/local/` 下复制 `calibration.yaml`。如果使用自动采集，再复制 `waypoints.yaml`，将本地配置中的 `waypoints` 指向 `config/local/waypoints.yaml`。命令从项目根目录运行，配置中的相对路径以项目根目录为准。

将板牢固固定在工位上，使 D405 在拍摄位置能看到板，D435i 能看到同一板的印刷面。两路采集之间保持板和 D435i 固定。核对板规格后设置 `board.confirmed: true`，用预览检查清晰度。建议 D405 采 20–30 个不同视角，至少 12 个有效点。让法兰绕至少两个轴改变角度，并改变板距和板在画面中的位置。

## 右腕自动采集

1. 按实际接线填写右从臂 CAN 接口，隔离该臂，退出主臂联动和其他控制节点。使用原厂工具使能右从臂，并确认六轴固件碰撞保护均开启，再设置 `isolated_right_follower_confirmed: true`。操作者须能触及物理急停。
2. 配置障碍盒与工具包络。障碍盒以右臂基座为参考，包住台面、支架、相邻设备与固定板。工具盒以法兰为参考，包住夹爪、相机及支架。盒体用米填写 `center_m: [x, y, z]` 与 `size_m: [x, y, z]`。承载底座的台面可设置 `supports_base: true`。核对模型、安全距离和实物后设置 `scene.reviewed: true`。
3. 用现场示教取得六个关节角，按经过顺序填入 `waypoints.yaml`。每项的格式为 `{name: view_01, joints_deg: [J1, J2, J3, J4, J5, J6]}`，角度用度填写。相邻运动目标默认每轴最多相差 20°，采集前也会检查从实测起点到第一点的路径。

在 `calibration.yaml` 中设置拍摄策略。下面的配置让每段在关节角行程的 25%、50%、75% 处分别停车拍摄。端点仍依次到达。

```yaml
capture:
  at_waypoints: false
  between_waypoints: [0.25, 0.5, 0.75]
  settle_s: 0.8
  interval_s: 0.65
  frames_per_waypoint: 2
```

保留配置中的其他字段。比例在六个关节角之间线性插值。将 `at_waypoints` 设为 `true` 可同时拍端点。单个点可用 `capture: true` 或 `capture: false` 覆盖端点设置。给某个点添加 `capture_from_previous: [0.5]` 可单独指定进入该点的那段只在中点拍摄，填写 `[]` 可跳过那段的段间采集。默认仅拍端点，每次拍摄前连续停稳 1 秒。间隔或取帧等待会延长实际停留。

```bash
mkdir -p runs
.venv/bin/python -m handeye --config config/local/calibration.yaml preview wrist runs/wrist_preview.png
.venv/bin/python -m handeye --config config/local/calibration.yaml check wrist
.venv/bin/python -m handeye --config config/local/calibration.yaml collect wrist
```

`check wrist` 会列出每个运动目标及是否拍摄。自动模式默认速度 5%，预检官方模型、现场障碍和工具盒的几何间距，执行时监测关节反馈和固件碰撞。异常时停止发送目标并尝试电子急停。

## 右腕手动采集

将 `arm.channel` 指向只包含右从臂位姿反馈的 CAN 接口。同一接口若混有两台臂的反馈，采到的位姿可能串台。通过现场示教工具摆放右臂。采集程序通过 pyAgxArm 读取反馈，手动模式下运动与急停由现场操作者负责。

```bash
.venv/bin/python -m handeye --config config/local/calibration.yaml collect wrist --manual
```

摆好一个姿态后按 **Enter**。程序按 `settle_s` 确认连续停稳，再按 `frames_per_waypoint` 和 `interval_s` 拍摄。若拍摄过程中移动，停稳后按 **Enter** 重试。相同位置的重拍归入同一个标定点。拍够后输入 **q** 并回车结束。手动模式无需预设点位；若已配置并确认碰撞场景，程序也会检查拍摄位置的几何间距。

## 求解右腕与采集主视角

```bash
.venv/bin/python -m handeye --config config/local/calibration.yaml solve runs/实际采集目录
```

D435i 静态采集时，板须仍处于 D405 那轮采集的位置和朝向。确保机械臂避开 D435i 到板的视线后，执行以下命令。将两个目录名替换为实际采集目录。

```bash
.venv/bin/python -m handeye --config config/local/calibration.yaml preview front runs/front_preview.png
.venv/bin/python -m handeye --config config/local/calibration.yaml collect front
.venv/bin/python -m handeye --config config/local/calibration.yaml solve runs/实际主视角目录 \
  --wrist-run runs/已验收的实际右腕目录
```

D435i 阶段只操作相机，默认按间隔采 12 帧。程序将 D405 求得的 `T_base_board` 与 D435i 识别出的 `T_cam_front_board` 组合，得出 `T_base_cam_front`。如果移动了板，须在新位置重新采集匹配的两路数据。D435i 单一静态板姿态沿用出厂内参，留出帧用于检测图像拟合稳定性。实际基座外参会继承 D405 的误差，可用第二个固定板位置独立重做一组并比较两次外参。

- `capture.interval_s` 是相邻实拍的最小间隔，`frames_per_waypoint` 是每处采集姿态的拍摄张数。采集失败时已完整写入的图像和位姿仍可用于诊断和离线求解。
- 离线使用亚像素角点、板面 PnP、候选手眼初始化、带鲁棒损失的联合重投影优化。每点选一张 PnP 残差最低的图用于估计。默认用出厂内参。若板覆盖足够，可单独试验 `solver.refine_intrinsics` 并比较留出点表现。
- `result.json` 包含留出点与训练点的像素误差、空间闭环误差及相机参数。留出点最差 RMSE 高于阈值时，报告 `accepted: false` 且退出码为 2。实际抓取精度应在工作距离用独立已知点测量。

[实现与工位交接](docs/交接.md)
