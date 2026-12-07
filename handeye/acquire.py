import fcntl
import logging
import os
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2

from .arm import RightArm, pose_matrix
from .board import Board, load_board
from .camera import ColorCamera
from .geometry import Scene
from .settings import check_capture_settings, check_motion_settings, waypoints
from .storage import write_json


def collect(config, mode):
    settings = config["capture"]
    check_capture_settings(settings)
    if config["board"]["confirmed"] is not True:
        raise ValueError("请确认实物标定板的尺寸及编号后设置 board.confirmed")
    board_config = load_board(config["board"])
    board = Board(board_config)
    if mode == "front":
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

    check_motion_settings(config)
    points = waypoints(config)
    lock = Path("/tmp") / f"handeye-piperx-{config['arm']['channel']}.lock"
    with lock.open("a") as token:
        fcntl.flock(token, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with Scene(config["scene"]) as scene, ColorCamera(config["cameras"]["wrist"]) as camera:
            poll = config["arm"]["poll_s"]
            _warmup(camera, settings, poll)
            with RightArm(config["arm"]) as arm:
                arm.preflight(scene, points)
                run = _start_run(config, camera, board_config, mode, points)
                _capture_wrist(arm, scene, camera, board, points, run, config)
                write_json(run / "complete.json", {"waypoints": len(points)})
                return run


def _warmup(camera, settings, poll):
    deadline = time.monotonic() + settings["warmup_s"]
    while time.monotonic() < deadline:
        camera.discard()
        time.sleep(poll)
    camera.next(settings["frame_timeout_s"], lambda: None, poll)


def _start_run(config, camera, board_config, mode, points=None):
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    run = Path(config["capture"]["output_root"]) / f"{stamp}_{mode}"
    run.mkdir(parents=True)
    record = {
        "schema": 1, "mode": mode, "camera": camera.intrinsics, "board": board_config,
        "capture": config["capture"],
    }
    if points is not None:
        record.update({
            "arm": config["arm"], "scene": config["scene"],
            "waypoints_deg": [{"name": name, "joints_deg": q.tolist()} for name, q in points],
        })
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
        ready_at = time.monotonic() + settings["interval_s"]
        accepted += _save_frame(run, f"{index:04d}_001.png", image, board, config["solver"], {
            "point_index": index, "camera_frame": timing,
        })
    logging.info("D435i 静态标定板初检通过 %d/%d 帧", accepted, settings["front_frames"])


def _capture_wrist(arm, scene, camera, board, points, run, config):
    settings = config["capture"]
    poll = config["arm"]["poll_s"]
    ready_at = 0.0
    for index, (name, target) in enumerate(points, start=1):
        logging.info("前往点位 %d/%d %s", index, len(points), name)
        settled = arm.move_and_settle(scene, name, target, settings["settle_s"])
        accepted = 0

        def guard():
            feedback = arm.feedback()
            scene.check(feedback[0])
            if not arm.still(settled, feedback, target):
                raise RuntimeError(f"{name} 拍摄时机械臂离开稳定范围")
            return feedback

        for frame_index in range(1, settings["frames_per_waypoint"] + 1):
            while time.monotonic() < ready_at:
                guard()
                time.sleep(poll)
            image, timing = camera.next(settings["frame_timeout_s"], guard, poll)
            joints, pose, _ = guard()
            ready_at = time.monotonic() + settings["interval_s"]
            filename = f"{index:04d}_{frame_index:03d}.png"
            accepted += _save_frame(run, filename, image, board, config["solver"], {
                "point_index": index, "point": name, "camera_frame": timing,
                "joints_deg": joints.tolist(), "T_base_flange": pose_matrix(pose).tolist(),
            })
            guard()
        logging.info("点位 %s 初检通过 %d/%d 帧", name, accepted, settings["frames_per_waypoint"])
