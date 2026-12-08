# Piper X 双相机手眼标定

可单独标定右从臂腕部 D405，也可在同一块固定板上完成 D405 与固定视角 D435i 的联合标定。每轮采集结束后自动求解，结果写入该轮采集目录的 `result.json`。输出为平移单位是米的 4×4 齐次变换。矩阵 `T_A_B` 将 B 坐标中的点变换到 A，Cam 表示 RealSense 彩色光学坐标系。

| 模式 | 标定板安装 | 默认彩色流 | 外参 |
| --- | --- | --- | --- |
| `wrist` | 牢固固定到工位，采集全程保持不动 | D405，1280×720，15 fps | `T_flange_cam_wrist` |
| `front` | 沿用 D405 阶段固定在工位上的板，保持位置和朝向 | D435i，1920×1080，15 fps | `T_base_cam_front` |

相机按设备序列号开启原生彩色流。一轮只开启所需相机，保留原始分辨率的无损 PNG 和同一硬件流报告的内参、畸变及帧号。实物板沿用 [旧仓库的 150 个 ArUco 标记映射](https://github.com/taiyigong333/hand_eye_2_moniter/blob/main/assets/boards/aruco_id_map_new.json)。板面要平，视野应覆盖尽量多标记，避开反光。D405 的标定板应处在该镜头清晰对焦的距离。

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

配置目录按用途划分。工位参数和实际路线放在 `config/local/`，该目录不随 Git 提交。

```text
config/
├── calibration.yaml             # 相机、机械臂、采集和求解的默认参数
├── boards/aruco_id_map.json      # 标定板编号
├── routes/example.yaml          # 路线点位格式
└── local/
    ├── calibration.yaml         # 工位参数副本
    └── routes/wrist.yaml         # 默认实际路线，由示教命令生成
```

```bash
mkdir -p config/local
cp -n config/calibration.yaml config/local/calibration.yaml
```

命令从项目根目录运行，配置中的相对路径以项目根目录为准。预览用的 PNG 路径需要尚未存在，重复预览时换个文件名。

在 `config/local/calibration.yaml` 核对要使用的相机序列号、右从臂 CAN 接口和标定板 ID。测量标定板后填写以下两个尺寸（单位为米），再设置 `board.confirmed: true`。

- `board.marker_length_m` 量单个 ArUco 最外圈黑框的外沿到外沿，白边不计入。
- `board.cell_length_m` 量板上单格的节距。按默认 ID 映射，从第一排 ID 0 的黑框左外沿量到 ID 9 的黑框左外沿，总距离除以 18。

## 流程一：单独标定腕部 D405

1. 将标定板固定在工位上，使 D405 在各个拍摄姿态都能清楚看到印刷面。整个采集过程中保持板不动。
2. 预览 D405，确认图像清晰、反光少，并且标记能被识别。

   ```bash
   mkdir -p runs
   .venv/bin/python -m handeye --config config/local/calibration.yaml preview wrist runs/wrist_preview.png
   ```
3. 从下面的手动摆位和自动走点中选一种。建议采 20–30 个不同姿态，默认求解至少需要 12 个有效点。让法兰绕至少两个轴转动，同时改变拍摄距离和板在画面中的位置。
4. 采集结束后等终端提示验收结果。打开本轮 `runs/<时间戳>_wrist/result.json`，确认 `accepted: true`，取 `transforms.T_flange_cam_wrist` 作为腕部外参。文件里还包含固定板相对右臂基座的位姿 `T_base_board`。

### 手动摆位

将 `arm.channel` 指向只包含右从臂位姿反馈的 CAN 接口。同一接口若混有两台臂的反馈，采到的位姿可能串台。通过现场示教工具摆放右臂。采集程序通过 pyAgxArm 读取反馈，手动模式下运动与急停由现场操作者负责。

```bash
.venv/bin/python -m handeye --config config/local/calibration.yaml collect wrist --manual
```

摆好一个姿态后按 **Enter**。程序按 `settle_s` 确认连续停稳，再按 `frames_per_waypoint` 和 `frame_interval_s` 拍摄。若拍摄过程中移动，停稳后按 **Enter** 重试。相同位置的重拍归入同一个标定点。拍够后输入 **q** 并回车结束采集，程序随即开始求解。手动模式无需预设点位；若已配置并确认碰撞场景，程序也会检查拍摄位置的几何间距。

### 自动走点

1. 按实际接线填写右从臂 CAN 接口，隔离该臂，退出主臂联动和其他控制节点。使用原厂工具使能右从臂，并确认六轴固件碰撞保护均开启，再设置 `isolated_right_follower_confirmed: true`。操作者须能触及物理急停。
2. 配置障碍盒与工具包络。障碍盒以右臂基座为参考，包住台面、支架、相邻设备与固定板。工具盒以法兰为参考，包住夹爪、相机及支架。盒体用米填写 `center_m: [x, y, z]` 与 `size_m: [x, y, z]`。承载底座的台面可设置 `supports_base: true`。核对模型、安全距离和实物后设置 `scene.reviewed: true`。
3. 按经过顺序示教并保存点位，或按 `config/routes/example.yaml` 的格式手填六个关节角。相邻运动目标默认每轴最多相差 20°，采集前也会检查从实测起点到第一点的路径。

#### 示教保存点位

用工位示教工具把右臂摆到目标姿态，停稳后执行一条命令。每执行一次，程序通过 pyAgxArm 读当前关节角，并按顺序追加到独立路线 YAML。此步骤无需相机或标定板。

```bash
.venv/bin/python -m handeye --config config/local/calibration.yaml record-waypoint view_01
# 摆到下一个目标姿态后再执行
.venv/bin/python -m handeye --config config/local/calibration.yaml record-waypoint view_02
```

默认写到 `waypoints` 指定的文件，文件不存在时会创建。要另存一条路线，可为录点命令加 `--output config/local/routes/bench_b.yaml`，再把本地参数中的 `waypoints` 指向该文件。加 `--capture` 可标记该端点也拍照。重复名称会被拒绝，已有点位可直接在路线 YAML 中修改。录点只确认当前姿态稳定，完整运动路线在自动采集前预检。

#### 定时停车拍摄

在 `config/local/calibration.yaml` 中用秒设置自动拍摄间隔。下面的例子每累计运动 3 秒触发一次暂停，确认连续停稳 0.8 秒后拍摄，再继续前往当前目标点。跨过路线点时继续累计运动时间，停稳和拍照期间不计时。

```yaml
capture:
  at_waypoints: false
  interval_s: 3.0
  settle_s: 0.8
  frame_interval_s: 0.65
  frames_per_waypoint: 2
```

保留配置中的其他字段。默认停稳时间为 1 秒。若还想在端点拍摄，将 `at_waypoints` 设为 `true`，或给单个点设置 `capture: true`。端点拍摄后也会重新计时。若运动时间短于间隔且没有配置端点拍摄，本轮会采到 0 个点。旧版配置中的 `between_waypoints` 和 `capture_from_previous` 可删除。旧配置里的 `interval_s` 现在表示自动行进的暂停间隔，原来的连拍间隔可填到 `frame_interval_s`。

```bash
.venv/bin/python -m handeye --config config/local/calibration.yaml check wrist
.venv/bin/python -m handeye --config config/local/calibration.yaml collect wrist
```

`check wrist` 会列出运动目标、额外拍照的端点和设定的时间间隔。自动模式默认速度 5%，预检官方模型、现场障碍和工具盒的几何间距，执行时监测关节反馈和固件碰撞。暂停后若无法确认停稳、拍摄期间发生位移或继续后超时，程序会退出并尝试电子急停。路线正常走完后自动求解。

## 流程二：联合标定腕部 D405 与固定视角 D435i

1. 把板固定在两路相机都能看到印刷面的位置。拍摄前固定 D435i，整个联合流程保持板和 D435i 的位置及朝向。分别预览两路相机，确认都能识别标记。

   ```bash
   mkdir -p runs
   .venv/bin/python -m handeye --config config/local/calibration.yaml preview wrist runs/joint_wrist_preview.png
   .venv/bin/python -m handeye --config config/local/calibration.yaml preview front runs/front_preview.png
   ```
2. 完成腕部采集和自动求解。手动摆位使用下列命令，已有示教路线时也可按上面的自动走点步骤执行。确认腕部 `result.json` 中的 `accepted` 为 `true`，记下终端显示的本轮 `_wrist` 目录。求解未通过时先补做腕部标定。

   ```bash
   .venv/bin/python -m handeye --config config/local/calibration.yaml collect wrist --manual
   ```
3. 把机械臂摆到不遮挡 D435i 的位置。运行下列命令，将 `实际腕部测量目录` 替换为上一步实际的目录名。

   ```bash
   .venv/bin/python -m handeye --config config/local/calibration.yaml collect front \
     --wrist-run runs/实际腕部测量目录
   ```
4. D435i 默认自动拍 12 帧。拍完后程序用腕部结果中的 `T_base_board` 求固定视角外参，在本轮 `runs/<时间戳>_front/result.json` 中保存结果及所引用的腕部目录。确认 `accepted: true` 后，从腕部和固定视角各自的结果文件取 `T_flange_cam_wrist` 和 `T_base_cam_front`。

若中途移动了板，按新位置重采两路。固定视角的留出误差衡量单个板姿态在图像上的拟合，基座外参也受到腕部结果的误差影响。实际抓取精度应在工作距离用独立已知点测量。

## 结果与离线重算

- 默认每轮在 `capture.output_root`（`runs`）下新建目录，保存原始 PNG、采集记录和求解结果。求解时同时显示当前目录和结果路径。
- 留出误差超阈值时，`result.json` 记录 `accepted: false` 和误差，命令返回 2。有效数据不足或求解报错时，本轮已有图像和采集记录仍保留，终端会报告原因。
- 默认采集后自动求解。已有数据需要重算时，可直接运行下面的 `solve` 命令，结果写回对应测量目录。需要只保存原始数据时，给 `collect` 加 `--capture-only`。

```bash
.venv/bin/python -m handeye --config config/local/calibration.yaml solve runs/实际腕部测量目录
.venv/bin/python -m handeye --config config/local/calibration.yaml solve runs/实际固定视角测量目录 \
  --wrist-run runs/实际腕部测量目录
```

[实现与工位交接](docs/交接.md)
