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

在 `config/local/` 下复制 `calibration.yaml` 和 `waypoints.yaml`，将本地配置里的 `waypoints` 指向本地点位文件。命令从项目根目录运行，配置中的相对路径以项目根目录为准。

1. 检查右从臂的物理 CAN 接线，使用独享 CAN，退出主臂联动和其他控制节点。现场使用原厂工具使能右从臂，并确认六轴固件碰撞保护均开启。现场人员须能触及物理急停。根据实际接线填写接口，再设置 `isolated_right_follower_confirmed: true`。
2. 将板牢固固定在工位上，确保 D405 沿点位能看到板，D435i 能看到同一板的印刷面。两次采集之间保持板和 D435i 固定。用预览检查清晰度，核对实物规格后设置 `board.confirmed: true`。
3. 为 D405 自动走点配置障碍盒与工具包络。障碍盒以右臂基座为参考，包住台面、支架、相邻设备与固定板。工具盒以法兰为参考，包住夹爪、相机及支架。盒体以米填写 `center_m: [x, y, z]` 与 `size_m: [x, y, z]`，沿所属坐标系轴对齐。承载底座的台面可设置 `supports_base: true`，仅允许它接触底座。核对安全距离、官方模型和工位安装后设置 `scene.reviewed: true`。
4. 用现场示教获得六关节角，按顺序填点。例如一条记录的格式为 `{name: view_01, joints_deg: [J1, J2, J3, J4, J5, J6]}`，用实际角度替换 `J1` 至 `J6`。建议 D405 采 20–30 个视角，至少 12 个有效点。让法兰绕至少两个轴改变角度，改变板距和在画面中的位置。相邻点默认每轴最多相差 20°，并在预检时检查从实测起点到第一点的路径。

## 采集与求解

```bash
mkdir -p runs
.venv/bin/python -m handeye --config config/local/calibration.yaml preview wrist runs/wrist_preview.png
.venv/bin/python -m handeye --config config/local/calibration.yaml check wrist
.venv/bin/python -m handeye --config config/local/calibration.yaml collect wrist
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

- 默认速度 5%。程序在运动前对官方模型、现场障碍、工具盒做离散碰撞检查，并在执行时检查实测关节位置、反馈新鲜度及固件碰撞信号。异常后停止发运动目标，并请求控制器急停。障碍检查依赖现场建模和离散采样，固件碰撞保护在触碰后触发。现场首次执行时应由操作者全程观察。
- D405 每点到位并持续稳定至少 1 秒后才取新帧。`capture.interval_s` 是相邻实拍的最小间隔，`frames_per_waypoint` 是每点拍摄张数。采集失败时已完整写入的图像和位姿仍可用于诊断和离线求解。
- 离线使用亚像素角点、板面 PnP、候选手眼初始化、带鲁棒损失的联合重投影优化。每点选一张 PnP 残差最低的图用于估计。默认用出厂内参。若板覆盖足够，可单独试验 `solver.refine_intrinsics` 并比较留出点表现。
- `result.json` 包含留出点与训练点的像素误差、空间闭环误差及相机参数。留出点最差 RMSE 高于阈值时，报告 `accepted: false` 且退出码为 2。实际抓取精度应在工作距离用独立已知点测量。

[实现与工位交接](docs/交接.md)
