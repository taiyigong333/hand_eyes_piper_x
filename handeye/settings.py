import logging
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


def load_yaml(path):
    with Path(path).open(encoding="utf-8") as stream:
        result = yaml.safe_load(stream)
    if not isinstance(result, dict):
        raise ValueError(f"配置必须是映射：{path}")
    return result


@dataclass
class RouteStop:
    name: str
    joints_deg: np.ndarray
    capture: bool


def joint_limits(arm):
    limits = np.asarray(arm["limits_deg"], dtype=float)
    if limits.shape != (6, 2) or not np.isfinite(limits).all() or np.any(limits[:, 0] >= limits[:, 1]):
        raise ValueError("limits_deg 必须包含六组递增的有限关节限位")
    return limits


def waypoint_path(cfg):
    path = Path(cfg["waypoints"])
    if path == Path("config/waypoints.yaml") and not path.exists():
        return Path("config/local/routes/wrist.yaml")
    return path


def wrist_route(cfg, *, entries=None):
    if entries is None:
        path = waypoint_path(cfg)
        if not path.is_file():
            raise ValueError(f"找不到点位文件 {path}，可用 record-waypoint 保存当前点位")
        entries = load_yaml(path)["wrist"]
    limits = joint_limits(cfg["arm"])
    if not isinstance(entries, list) or not entries:
        raise ValueError("右腕采集尚未配置点位")
    settings = cfg["capture"]
    if settings.get("between_waypoints") or any("capture_from_previous" in entry for entry in entries):
        logging.warning("旧版段间比例已停用，自动拍摄间隔请填写 capture.interval_s（秒）")
    default_capture = settings.get("at_waypoints", False)
    if type(default_capture) is not bool:
        raise ValueError("at_waypoints 须为 true 或 false")
    anchors, route = {}, []
    tolerance = cfg["arm"]["arrival_deg"]
    for entry in entries:
        name = entry["name"]
        angles = np.asarray(entry["joints_deg"], dtype=float)
        if not isinstance(name, str) or not name.strip() or name in anchors:
            raise ValueError(f"点位名为空或重复：{name!r}")
        if angles.shape != (6,) or not np.isfinite(angles).all():
            raise ValueError(f"{name} 需要六个有限的关节角")
        if np.any(angles < limits[:, 0]) or np.any(angles > limits[:, 1]):
            raise ValueError(f"{name} 超出关节限位")
        if any(np.max(np.abs(angles - previous)) <= tolerance for previous in anchors.values()):
            raise ValueError(f"{name} 与已有点位重合")
        take_photo = entry.get("capture", default_capture)
        if type(take_photo) is not bool:
            raise ValueError(f"{name} 的 capture 须为 true 或 false")
        anchors[name] = angles
        route.append(RouteStop(name, angles, take_photo))
    return route


def frame_interval(capture):
    return capture["frame_interval_s"] if "frame_interval_s" in capture else capture["interval_s"]


def wrist_target(capture):
    target = capture.get("wrist_target_views", 30)
    if type(target) is not int or target < 1:
        raise ValueError("wrist_target_views 须为正整数")
    return target


def check_capture_settings(capture):
    for key in ("frame_timeout_s", "warmup_s", "camera_poll_s"):
        if not np.isfinite(capture[key]) or capture[key] <= 0:
            raise ValueError(f"{key} 必须是有限正数")
    gap = frame_interval(capture)
    if not np.isfinite(gap) or gap < 0:
        raise ValueError("frame_interval_s 必须为有限非负数")


def check_wrist_settings(cfg):
    arm, capture = cfg["arm"], cfg["capture"]
    check_capture_settings(capture)
    wrist_target(capture)
    joint_limits(arm)
    for section, keys in (
        (arm, ("arrival_deg", "stationary_deg", "flange_drift_mm",
               "flange_drift_deg", "feedback_timeout_s", "poll_s")),
        (capture, ("settle_s",)),
    ):
        for key in keys:
            if not np.isfinite(section[key]) or section[key] <= 0:
                raise ValueError(f"{key} 必须是有限正数")
    if arm["poll_s"] > 0.05 or not arm["poll_s"] < arm["feedback_timeout_s"] <= 0.5:
        raise ValueError("反馈监控周期最多 50 ms，超时须大于周期且不超过 500 ms")
    if type(capture["frames_per_waypoint"]) is not int or capture["frames_per_waypoint"] < 1:
        raise ValueError("每个采集位姿至少拍摄一帧")


def check_motion_settings(cfg):
    arm, scene = cfg["arm"], cfg["scene"]
    check_wrist_settings(cfg)
    interval = cfg["capture"]["interval_s"]
    pause_timeout = arm.get("pause_timeout_s", 3.0)
    if not np.isfinite(interval) or interval <= 0:
        raise ValueError("自动拍摄的 interval_s 必须为有限正数")
    if not np.isfinite(pause_timeout) or pause_timeout <= 0:
        raise ValueError("pause_timeout_s 必须为有限正数")
    for section, keys in (
        (arm, ("max_step_deg", "motion_timeout_s")),
        (scene, ("margin_m", "self_margin_m", "sample_step_deg",
                 "model_pose_tolerance_mm", "model_pose_tolerance_deg")),
    ):
        for key in keys:
            if not np.isfinite(section[key]) or section[key] <= 0:
                raise ValueError(f"{key} 必须是有限正数")
    if type(arm["speed_percent"]) is not int or not 1 <= arm["speed_percent"] <= 10:
        raise ValueError("标定速度必须为 1–10%")
    if arm["max_step_deg"] > 20 or scene["sample_step_deg"] > 0.5:
        raise ValueError("相邻运动目标最大关节差应不超过 20°，碰撞检查步长应不超过 0.5°")
