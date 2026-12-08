import fcntl
import hashlib
import logging
import os
import time
from contextlib import contextmanager, nullcontext
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

from .arm import RightArm, SettleTimeout, pose_matrix
from .board import Board, load_board
from .camera import ColorCamera
from .geometry import Scene
from .settings import (
    check_capture_settings, check_motion_settings, check_wrist_settings, frame_interval, load_yaml,
    waypoint_path, wrist_route, wrist_target,
)
from .storage import write_json, write_yaml


class PoseChanged(RuntimeError):
    pass


@contextmanager
def _arm_lock(config):
    lock = Path("/tmp") / f"handeye-piperx-{config['arm']['channel']}.lock"
    with lock.open("a") as token:
        fcntl.flock(token, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


def _manual_timeout(settings):
    timeout = settings.get("manual_timeout_s", 10.0)
    if not np.isfinite(timeout) or timeout <= 0:
        raise ValueError("manual_timeout_s 须为有限正数")
    return timeout


def record_waypoint(config, name, *, output=None, capture=False):
    check_wrist_settings(config)
    if not name.strip():
        raise ValueError("点位名不能为空")
    path = Path(output) if output is not None else waypoint_path(config)
    if path.suffix.lower() not in (".yaml", ".yml"):
        raise ValueError("点位文件须使用 .yaml 或 .yml 后缀")
    path.parent.mkdir(parents=True, exist_ok=True)
    route_key = hashlib.sha256(os.fsencode(path.resolve())).hexdigest()
    lock = Path("/tmp") / f"handeye-route-{route_key}.lock"
    with _arm_lock(config), lock.open("a") as token:
        fcntl.flock(token, fcntl.LOCK_EX)
        route_file = load_yaml(path) if path.exists() else {"wrist": []}
        entries = route_file.get("wrist")
        if not isinstance(entries, list):
            raise ValueError(f"{path} 须是包含 wrist 点位列表的独立配置")
        if any(entry["name"] == name for entry in entries):
            raise ValueError(f"{path} 已有名为 {name} 的点位")
        settings = config["capture"]
        with RightArm(config["arm"], read_only=True) as arm:
            joints, _, _ = arm.wait_stable(settings["settle_s"], _manual_timeout(settings), name=name)
        entry = {"name": name, "joints_deg": np.round(joints, 4).tolist()}
        if capture:
            entry["capture"] = True
        updated = [*entries, entry]
        wrist_route(config, entries=updated)
        write_yaml(path, {**route_file, "wrist": updated})
    return path, entry["joints_deg"]


def collect(config, mode, *, manual=False):
    settings = config["capture"]
    check_capture_settings(settings)
    if config["board"]["confirmed"] is not True:
        raise ValueError("请确认实物标定板的尺寸及编号后设置 board.confirmed")
    board_config = load_board(config["board"])
    board = Board(board_config)
    if mode == "front":
        if manual:
            raise ValueError("--manual 仅支持右腕 D405 采集")
        count = settings["front_frames"]
        if type(count) is not int or count < config["solver"]["min_front_frames"]:
            raise ValueError("front_frames 须至少等于 min_front_frames")
        poll = settings["camera_poll_s"]
        with ColorCamera(config["cameras"]["front"]) as camera:
            _warmup(camera, settings, poll)
            run = _start_run(config, camera, board_config, mode)
            _capture_front(camera, board, run, config, poll)
            write_json(run / "complete.json", {"frames": count})
            return run

    route = None
    if manual:
        check_wrist_settings(config)
        manual_timeout = _manual_timeout(settings)
    else:
        check_motion_settings(config)
        route = wrist_route(config)
    scene_context = (Scene(config["scene"]) if not manual or config["scene"]["reviewed"] is True
                     else nullcontext())
    with _arm_lock(config):
        with scene_context as scene, ColorCamera(config["cameras"]["wrist"]) as camera:
            poll = config["arm"]["poll_s"]
            _warmup(camera, settings, poll)
            with RightArm(config["arm"], read_only=manual) as arm:
                if route is not None:
                    arm.preflight(scene, route)
                run = _start_run(config, camera, board_config, mode, route)
                if manual:
                    captured = _capture_manual(arm, scene, camera, board, run, config, manual_timeout)
                    write_json(run / "complete.json", {"capture_points": captured})
                else:
                    captured = _capture_wrist(arm, scene, camera, board, route, run, config)
                    write_json(run / "complete.json", {
                        "waypoints": len(route), "capture_points": captured,
                    })
                return run


def _warmup(camera, settings, poll):
    deadline = time.monotonic() + settings["warmup_s"]
    while time.monotonic() < deadline:
        camera.discard()
        time.sleep(poll)
    camera.next(settings["frame_timeout_s"], lambda: None, poll)


def new_run_directory(output_root, mode):
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    run = Path(output_root) / f"{stamp}_{mode}"
    run.mkdir(parents=True)
    return run


def _start_run(config, camera, board_config, mode, route=None):
    run = new_run_directory(config["capture"]["output_root"], mode)
    record = {
        "schema": 1, "mode": mode, "camera": camera.intrinsics, "board": board_config,
        "capture": config["capture"],
    }
    if mode == "wrist":
        record.update({
            "arm": config["arm"], "scene": config["scene"],
            "capture_mode": "manual" if route is None else "auto",
        })
    if route is not None:
        record["waypoints_deg"] = [
            {"name": stop.name, "joints_deg": stop.joints_deg.tolist(), "capture": stop.capture}
            for stop in route
        ]
    write_json(run / "session.json", record)
    logging.info("采集目录 %s", run)
    return run


def _save_frame(run, filename, image, board, solver, details):
    markers, area = 0, 0.0
    try:
        _, _, markers, area = board.detect(image)
    except ValueError as exc:
        logging.warning("%s：%s", filename, exc)
    partial = run / f".{filename}"
    if not cv2.imwrite(str(partial), image):
        raise OSError(f"写入图像失败：{partial}")
    os.replace(partial, run / filename)
    write_json(run / Path(filename).with_suffix(".json"), {
        **details, "image": filename, "markers": markers, "image_hull_fraction": area,
    })
    return markers >= solver["min_markers"] and area >= solver["min_image_hull_fraction"]


def _capture_front(camera, board, run, config, poll):
    settings = config["capture"]
    ready_at = 0.0
    accepted = 0
    for index in range(1, settings["front_frames"] + 1):
        time.sleep(max(0.0, ready_at - time.monotonic()))
        image, timing = camera.next(settings["frame_timeout_s"], lambda: None, poll)
        ready_at = time.monotonic() + frame_interval(settings)
        accepted += _save_frame(run, f"{index:04d}_001.png", image, board, config["solver"], {
            "point_index": index, "camera_frame": timing,
        })
    logging.info("D435i 静态标定板初检通过 %d/%d 帧", accepted, settings["front_frames"])


def _wrist_frames(arm, camera, config, settled, ready_at, name, *, target=None, check=None):
    settings = config["capture"]
    poll = config["arm"]["poll_s"]

    def guard():
        feedback = arm.feedback()
        if check is not None:
            check(feedback[0])
        if not arm.still(settled, feedback, target):
            raise PoseChanged(f"{name} 拍摄时机械臂离开稳定范围")
        return feedback

    for _ in range(settings["frames_per_waypoint"]):
        while time.monotonic() < ready_at:
            guard()
            time.sleep(poll)
        image, timing = camera.next(settings["frame_timeout_s"], guard, poll)
        joints, pose, _ = guard()
        ready_at = time.monotonic() + frame_interval(settings)
        yield ready_at, image, {
            "camera_frame": timing, "joints_deg": joints.tolist(),
            "T_base_flange": pose_matrix(pose).tolist(),
        }
        guard()


def _capture_wrist(arm, scene, camera, board, route, run, config):
    settings = config["capture"]
    poses = []
    usable_points = set()
    target_views = wrist_target(settings)
    ready_at = 0.0
    capture_index = 0

    def on_capture(name, settled, target, trigger):
        nonlocal ready_at, capture_index
        capture_index += 1
        point_index = _point_index(poses, settled[0], config["arm"]["arrival_deg"])
        accepted = 0
        samples = _wrist_frames(
            arm, camera, config, settled, ready_at, name, target=target, check=scene.check,
        )
        for frame_index, (ready_at, image, details) in enumerate(samples, start=1):
            filename = f"{capture_index:04d}_{frame_index:03d}.png"
            accepted += _save_frame(run, filename, image, board, config["solver"], {
                **details, "point_index": point_index, "point": name, "capture_trigger": trigger,
            })
        if accepted:
            usable_points.add(point_index)
        logging.info("前往 %s 的第 %d 次采集初检通过 %d/%d 帧，腕部进度 %d/%d",
                     name, capture_index, accepted, settings["frames_per_waypoint"],
                     len(usable_points), target_views)

    interval = settings["interval_s"]
    remaining = interval
    for index, stop in enumerate(route, start=1):
        logging.info("前往点位 %d/%d %s", index, len(route), stop.name)
        # 达到拍摄目标后，仍按预检路线走到原定终点。
        remaining = arm.move_timed(scene, stop, remaining=remaining, interval=interval,
                                   settle_s=settings["settle_s"], on_capture=on_capture,
                                   capture_needed=lambda: len(usable_points) < target_views)
    if len(usable_points) < target_views:
        logging.warning("路线已结束，腕部初检通过 %d/%d 个不同姿态", len(usable_points), target_views)
    return len(poses)


def _capture_manual(arm, scene, camera, board, run, config, timeout):
    settings = config["capture"]
    check = scene.check if scene is not None else None
    poses = []
    usable_points = set()
    target_views = wrist_target(settings)
    attempt = 0
    ready_at = 0.0
    print(f"每次摆好按 Enter 拍摄，达到 {target_views} 个初检通过的不同姿态后自动结束。"
          "输入 q 可提前结束。", flush=True)
    while len(usable_points) < target_views:
        try:
            action = input("Enter 拍摄 / q 结束 > ").strip().lower()
        except EOFError:
            break
        if action == "q":
            break
        if action:
            logging.warning("请输入 Enter 或 q")
            continue
        try:
            settled = arm.wait_stable(settings["settle_s"], timeout)
            if scene is not None:
                scene.verify_pose(settled[0], settled[1])
            frames = []
            for ready_at, image, details in _wrist_frames(
                arm, camera, config, settled, ready_at, "手动位姿", check=check,
            ):
                frames.append((image, details))
        except (SettleTimeout, PoseChanged) as exc:
            logging.warning("%s，请停止移动后重试", exc)
            continue

        idx = _point_index(poses, settled[0], config["arm"]["arrival_deg"])
        attempt += 1
        accepted = 0
        for frame_index, (image, details) in enumerate(frames, start=1):
            filename = f"{attempt:04d}_{frame_index:03d}.png"
            accepted += _save_frame(run, filename, image, board, config["solver"], {
                **details, "point_index": idx, "point": f"manual_{idx:04d}",
            })
        if accepted:
            usable_points.add(idx)
        logging.info("手动点 %d 初检通过 %d/%d 帧，腕部进度 %d/%d",
                     idx, accepted, len(frames), len(usable_points), target_views)
    return len(poses)


def _point_index(poses, joints, tolerance):
    # 同一姿态的多次采集沿用点号，避免训练和留出组分别使用几何上相同的视图。
    for index, previous in enumerate(poses, start=1):
        if np.max(np.abs(joints - previous)) <= tolerance:
            return index
    poses.append(joints.copy())
    return len(poses)
