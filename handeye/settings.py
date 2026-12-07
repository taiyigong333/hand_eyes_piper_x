from pathlib import Path

import numpy as np
import yaml


def load_yaml(path):
    with Path(path).open(encoding="utf-8") as stream:
        result = yaml.safe_load(stream)
    if not isinstance(result, dict):
        raise ValueError(f"配置必须是映射：{path}")
    return result


def waypoints(cfg):
    entries = load_yaml(cfg["waypoints"])["wrist"]
    limits = np.asarray(cfg["arm"]["limits_deg"], dtype=float)
    if limits.shape != (6, 2) or not np.isfinite(limits).all() or np.any(limits[:, 0] >= limits[:, 1]):
        raise ValueError("limits_deg 必须包含六组递增的有限关节限位")
    if not entries:
        raise ValueError("右腕采集尚未配置点位")
    names = set()
    points = []
    for entry in entries:
        name = entry["name"]
        angles = np.asarray(entry["joints_deg"], dtype=float)
        if not isinstance(name, str) or not name.strip() or name in names:
            raise ValueError(f"点位名为空或重复：{name!r}")
        if angles.shape != (6,) or not np.isfinite(angles).all():
            raise ValueError(f"{name} 需要六个有限的关节角")
        if np.any(angles < limits[:, 0]) or np.any(angles > limits[:, 1]):
            raise ValueError(f"{name} 超出关节限位")
        if any(np.max(np.abs(angles - previous)) <= cfg["arm"]["arrival_deg"] for _, previous in points):
            raise ValueError(f"{name} 与已有点位重合")
        names.add(name)
        points.append((name, angles))
    return points


def check_capture_settings(capture):
    for key in ("frame_timeout_s", "warmup_s", "camera_poll_s"):
        if not np.isfinite(capture[key]) or capture[key] <= 0:
            raise ValueError(f"{key} 必须是有限正数")
    if not np.isfinite(capture["interval_s"]) or capture["interval_s"] < 0:
        raise ValueError("interval_s 必须为有限非负数")


def check_motion_settings(cfg):
    arm, capture, scene = cfg["arm"], cfg["capture"], cfg["scene"]
    check_capture_settings(capture)
    for section, keys in (
        (arm, ("max_step_deg", "arrival_deg", "stationary_deg", "flange_drift_mm",
               "flange_drift_deg", "feedback_timeout_s", "motion_timeout_s", "poll_s")),
        (capture, ("settle_s",)),
        (scene, ("margin_m", "self_margin_m", "sample_step_deg",
                 "model_pose_tolerance_mm", "model_pose_tolerance_deg")),
    ):
        for key in keys:
            if not np.isfinite(section[key]) or section[key] <= 0:
                raise ValueError(f"{key} 必须是有限正数")
    if not isinstance(arm["speed_percent"], int) or not 1 <= arm["speed_percent"] <= 10:
        raise ValueError("标定速度必须为 1–10%")
    if arm["max_step_deg"] > 20 or scene["sample_step_deg"] > 0.5:
        raise ValueError("两点间最大关节差应不超过 20°，碰撞检查步长应不超过 0.5°")
    if arm["poll_s"] > 0.05 or not arm["poll_s"] < arm["feedback_timeout_s"] <= 0.5:
        raise ValueError("反馈监控周期最多 50 ms，超时须大于周期且不超过 500 ms")
    if capture["settle_s"] < 1 or type(capture["frames_per_waypoint"]) is not int or capture["frames_per_waypoint"] < 1:
        raise ValueError("settle_s 至少为 1 秒，每点至少拍摄一帧")
