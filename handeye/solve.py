import logging
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .board import Board
from .storage import read_json, write_json


@dataclass
class View:
    image: str
    point: int
    robot: np.ndarray | None
    points: np.ndarray
    pixels: np.ndarray
    pnp: np.ndarray
    pnp_rmse: float


def transform(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = np.asarray(rotation).reshape(3, 3)
    matrix[:3, 3] = np.asarray(translation).reshape(3)
    return matrix


def rigid_inverse(matrix):
    rotation = matrix[:3, :3].T
    return transform(rotation, -rotation @ matrix[:3, 3])


def rmse(errors):
    return float(np.sqrt(np.mean(np.sum(errors ** 2, axis=-1))))


def _project(pose, points, k, dist):
    rv = Rotation.from_matrix(pose[:3, :3]).as_rotvec()
    return cv2.projectPoints(points, rv, pose[:3, 3], k, dist)[0].reshape(-1, 2)


def _positive_depth(pose, points):
    return np.all((points @ pose[2, :3] + pose[2, 3]) > 0)


def _pnp(points, pixels, k, dist):
    # 共面标定板存在双解。保留正深度候选并用亚像素角点求精。
    _, rotations, translations, _ = cv2.solvePnPGeneric(points, pixels, k, dist, flags=cv2.SOLVEPNP_IPPE)
    candidates = []
    for rv, tv in zip(rotations, translations):
        if not np.isfinite(rv).all() or not np.isfinite(tv).all():
            continue
        rv, tv = cv2.solvePnPRefineLM(points, pixels, k, dist, rv, tv)
        pose = transform(cv2.Rodrigues(rv)[0], tv)
        if _positive_depth(pose, points):
            score = rmse(_project(pose, points, k, dist) - pixels)
            if np.isfinite(score):
                candidates.append((score, pose))
    if not candidates:
        raise ValueError("平面 PnP 无有效正深度解")
    return min(candidates, key=lambda candidate: candidate[0])


def _inverse_brown_intrinsics(camera, k, dist):
    if camera.get("realsense_model") != "inverse_brown_conrady" or not np.any(dist):
        return None
    import pyrealsense2 as rs

    intr = rs.intrinsics()
    intr.width, intr.height = camera["width"], camera["height"]
    intr.fx, intr.fy = float(k[0, 0]), float(k[1, 1])
    intr.ppx, intr.ppy = float(k[0, 2]), float(k[1, 2])
    intr.coeffs = dist.ravel().tolist()
    intr.model = rs.distortion.inverse_brown_conrady
    return intr


def _load_views(run, session, options, k, dist, *, inverse_brown=None):
    board = Board(session["board"])
    if inverse_brown is not None:
        from pyrealsense2 import rs2_deproject_pixel_to_point

    best = {}
    rejected = []
    for sidecar in sorted(run.glob("[0-9]*.json")):
        sample = read_json(sidecar)
        name = sample["image"]
        try:
            if Path(name).name != name:
                raise ValueError("图像路径无效")
            image = cv2.imread(str(run / name), cv2.IMREAD_COLOR)
            expected = (session["camera"]["height"], session["camera"]["width"])
            if image is None or image.shape[:2] != expected:
                raise ValueError(f"没有有效的原始分辨率图像 {expected}")
            points, pixels, markers, area = board.detect(image)
            if markers < options["min_markers"] or area < options["min_image_hull_fraction"]:
                raise ValueError(f"可用标记数 {markers} 或图像覆盖率 {area:.2%} 不足")
            if inverse_brown is not None:
                # 在同一相机坐标系中将原图角点投到理想针孔像面，原始 PNG 和内参保持原样。
                rays = np.array([rs2_deproject_pixel_to_point(inverse_brown, p, 1.0)
                                 for p in pixels.tolist()])
                pixels = rays[:, :2] @ k[:2, :2].T + k[:2, 2]
            score, pose = _pnp(points, pixels, k, dist)
            if score > options["max_pnp_rmse_px"]:
                raise ValueError(f"单帧 PnP 重投影 RMSE {score:.2f} px")
            robot = _rigid_matrix(sample["T_base_flange"]) if session["mode"] == "wrist" else None
            idx = sample["point_index"]
            candidate = View(name, idx, robot, points, pixels, pose, score)
            if idx not in best or score < best[idx].pnp_rmse:
                best[idx] = candidate
        except (ValueError, cv2.error) as exc:
            rejected.append({"image": name, "reason": str(exc)})
    return [best[i] for i in sorted(best)], rejected



def _rigid_matrix(values):
    matrix = np.asarray(values, dtype=float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0, 0, 0, 1])
            or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3))
            or not np.isclose(np.linalg.det(matrix[:3, :3]), 1.0)):
        raise ValueError("齐次位姿矩阵无效")
    return matrix


def _assert_excitation(views, options):
    relative = [rigid_inverse(views[0].robot) @ view.robot for view in views]
    rotations = Rotation.from_matrix([r[:3, :3] for r in relative]).as_rotvec()
    scale = np.linalg.svd(rotations, compute_uv=False) / np.sqrt(len(views))
    positions = np.array([v.robot[:3, 3] for v in views])
    translation_span = float(np.max(np.linalg.norm(positions[:, None] - positions[None, :], axis=2)))
    excitation = {"second_axis_deg": float(np.rad2deg(scale[1])), "translation_span_m": translation_span}
    if (excitation["second_axis_deg"] < options["min_rotation_second_axis_deg"]
            or translation_span < options["min_translation_span_m"]):
        raise ValueError(f"训练点位的旋转或平移覆盖不足：{excitation}")
    return excitation


def _prediction(view, x, y):
    return rigid_inverse(view.robot @ x) @ y


def _as_parameters(pose):
    return np.r_[Rotation.from_matrix(pose[:3, :3]).as_rotvec(), pose[:3, 3]]


def _from_parameters(values):
    return transform(Rotation.from_rotvec(values[:3]).as_matrix(), values[3:])


def _initial_estimates(views):
    a, c = [[getattr(v, key) for v in views] for key in ("robot", "pnp")]
    for name in ("PARK", "TSAI", "HORAUD", "ANDREFF", "DANIILIDIS"):
        try:
            r, t = cv2.calibrateHandEye(
                [m[:3, :3] for m in a], [m[:3, 3] for m in a],
                [m[:3, :3] for m in c], [m[:3, 3] for m in c],
                method=getattr(cv2, f"CALIB_HAND_EYE_{name}"),
            )
        except cv2.error:
            continue
        if not np.isfinite(r).all() or not np.isfinite(t).all() or not np.isclose(np.linalg.det(r), 1.0):
            continue
        x = transform(r, t)
        y_set = [a_i @ x @ c_i for a_i, c_i in zip(a, c)]
        y = transform(Rotation.from_matrix([v[:3, :3] for v in y_set]).mean().as_matrix(),
                      np.median([v[:3, 3] for v in y_set], axis=0))
        yield name, x, y


def _fit(views, k, dist, loss):
    def residual(parameters):
        x, y = _from_parameters(parameters[:6]), _from_parameters(parameters[6:])
        return np.concatenate([
            (_project(_prediction(v, x, y), v.points, k, dist) - v.pixels).ravel()
            for v in views
        ])

    initials = []
    for name, x, y in _initial_estimates(views):
        if not all(_positive_depth(_prediction(v, x, y), v.points) for v in views):
            continue
        params = np.r_[_as_parameters(x), _as_parameters(y)]
        errors = residual(params)
        if np.isfinite(errors).all():
            initials.append((np.median(np.abs(errors)), name, params))
    if not initials:
        raise ValueError("手眼初始化失败，请检查标记对应关系和姿态多样性")
    _, method, start = min(initials, key=lambda item: item[0])
    fit = least_squares(residual, start, loss="soft_l1", f_scale=loss, x_scale="jac", max_nfev=150)
    if not fit.success or not np.isfinite(fit.fun).all() or np.linalg.matrix_rank(fit.jac) < 12:
        raise ValueError(f"手眼联合重投影优化未收敛或不可观测：{fit.message}")
    return method, _from_parameters(fit.x[:6]), _from_parameters(fit.x[6:])


def _measure(views, x, y, k, dist):
    metrics = []
    for view in views:
        pose = _prediction(view, x, y)
        if not _positive_depth(pose, view.points):
            raise ValueError(f"{view.image} 的预测标定板位于相机后方")
        consistency = rigid_inverse(y) @ view.robot @ x @ view.pnp
        metrics.append({
            "point_index": view.point, "image": view.image, "pnp_rmse_px": view.pnp_rmse,
            "joint_rmse_px": rmse(_project(pose, view.points, k, dist) - view.pixels),
            "closure_mm": float(1000 * np.linalg.norm(consistency[:3, 3])),
            "closure_deg": float(np.rad2deg(Rotation.from_matrix(consistency[:3, :3]).magnitude())),
        })
    return metrics


def solve(run, options, *, wrist_run=None):
    run = Path(run)
    session = read_json(run / "session.json")
    if session["schema"] != 1 or session["mode"] not in ("wrist", "front"):
        raise ValueError("无法识别采集数据版本或模式")
    if session["mode"] == "front":
        if wrist_run is None:
            raise ValueError("D435i 间接标定需要 --wrist-run 指向同一板位姿的已验收 D405 采集目录")
        return _solve_front(run, session, options, Path(wrist_run))
    if wrist_run is not None:
        raise ValueError("--wrist-run 仅用于 D435i 间接标定")
    camera = session["camera"]
    k, dist = np.asarray(camera["matrix"], dtype=float), np.asarray(camera["distortion"], dtype=float)
    inverse_brown = _inverse_brown_intrinsics(camera, k, dist)
    if inverse_brown is not None:
        if options["refine_intrinsics"]:
            raise ValueError("Inverse Brown–Conrady 彩色流使用出厂内参，请关闭 solver.refine_intrinsics")
        dist = np.zeros(5)
    views, rejected = _load_views(run, session, options, k, dist, inverse_brown=inverse_brown)
    stride = options["held_out_every"]
    minimum = options["min_views"]
    if type(stride) is not int or stride < 3 or type(minimum) is not int or minimum < 8:
        raise ValueError("held_out_every 至少为 3，min_views 至少为 8")
    train = [view for i, view in enumerate(views, 1) if i % stride != 0]
    held_out = [view for i, view in enumerate(views, 1) if i % stride == 0]
    if len(views) < minimum or len(held_out) < 2 or len(train) < 6:
        raise ValueError(f"有效点位 {len(views)}，训练 {len(train)}，留出 {len(held_out)}。"
                         f"至少需要 {minimum} 个有效点位，含 6 个训练点和 2 个留出点；"
                         f"被拒帧：{rejected[:8]}")
    excitation = _assert_excitation(train, options)
    if options["refine_intrinsics"]:
        # 只用训练图估计内参；避免让留出集参与任何拟合。
        _, k, dist, *_ = cv2.calibrateCamera(
            [v.points.astype(np.float32) for v in train], [v.pixels.astype(np.float32) for v in train],
            (camera["width"], camera["height"]), k.copy(), dist.copy(),
            flags=cv2.CALIB_USE_INTRINSIC_GUESS,
        )
        for view in views:
            view.pnp_rmse, view.pnp = _pnp(view.points, view.pixels, k, dist)
    method, x, y = _fit(train, k, dist, options["robust_loss_px"])
    training, validation = [_measure(group, x, y, k, dist) for group in (train, held_out)]
    worst = max(v["joint_rmse_px"] for v in validation)
    passed = worst <= options["max_held_out_rmse_px"]
    transforms = {"T_flange_cam_wrist": x, "T_base_board": y}
    # 留出评估只使用训练拟合。验收通过后用全部有效点做最终优化。
    if passed:
        final_method, x, y = _fit(views, k, dist, options["robust_loss_px"])
        transforms = dict(zip(transforms, (x, y)))
    else:
        final_method = None
        transforms = {}
    report = {
        "mode": session["mode"], "accepted": passed, "unit_translation": "m",
        "transforms": {key: matrix.tolist() for key, matrix in transforms.items()},
        "camera": camera if inverse_brown is not None else {
            **camera, "matrix": k.tolist(), "distortion": dist.ravel().tolist(),
        },
        "excitation": excitation, "train_initialization": method, "final_initialization": final_method,
        "train": training, "held_out": validation, "rejected_frames": rejected,
        "held_out_worst_rmse_px": worst, "held_out_threshold_px": options["max_held_out_rmse_px"],
    }
    if inverse_brown is not None:
        report["reprojection_space"] = "rectified_pixels"
    write_json(run / "result.json", report)
    logging.info("留出集最差 RMSE %.3f px，结果 %s", worst, run / "result.json")
    return passed


def _fit_static_board(views, k, dist, loss):
    seed = min(views, key=lambda view: view.pnp_rmse).pnp

    def residual(parameters):
        pose = _from_parameters(parameters)
        return np.concatenate([
            (_project(pose, view.points, k, dist) - view.pixels).ravel() for view in views
        ])

    fit = least_squares(residual, _as_parameters(seed), loss="soft_l1", f_scale=loss,
                        x_scale="jac", max_nfev=100)
    if not fit.success or not np.isfinite(fit.fun).all() or np.linalg.matrix_rank(fit.jac) < 6:
        raise ValueError(f"D435i 静态标定板优化未收敛：{fit.message}")
    pose = _from_parameters(fit.x)
    if not all(_positive_depth(pose, view.points) for view in views):
        raise ValueError("静态标定板估计出现无效深度")
    return pose


def load_wrist_reference(wrist_run, board):
    # 打开 D435i 前先检查参考数据，避免采完后才发现无法联合求解。
    wrist_run = Path(wrist_run)
    wrist_session = read_json(wrist_run / "session.json")
    wrist_result = read_json(wrist_run / "result.json")
    if (wrist_session["mode"] != "wrist" or wrist_result["mode"] != "wrist"
            or wrist_result["accepted"] is not True):
        raise ValueError("引用数据须为已通过留出点验收的 D405 标定结果")
    for key in ("columns", "rows", "dictionary", "cell_length_m", "marker_length_m", "mapping"):
        if wrist_session["board"][key] != board[key]:
            raise ValueError(f"D405 和 D435i 的标定板几何不一致：{key}")
    base_board = _rigid_matrix(wrist_result["transforms"]["T_base_board"])
    return wrist_session, wrist_result, base_board


def _solve_front(run, session, options, wrist_run):
    wrist_session, wrist_result, base_board = load_wrist_reference(wrist_run, session["board"])
    camera = session["camera"]
    k, dist = np.asarray(camera["matrix"], dtype=float), np.asarray(camera["distortion"], dtype=float)
    inverse_brown = _inverse_brown_intrinsics(camera, k, dist)
    if inverse_brown is not None:
        dist = np.zeros(5)
    views, rejected = _load_views(run, session, options, k, dist, inverse_brown=inverse_brown)
    count = options["min_front_frames"]
    stride = options["held_out_every"]
    if type(count) is not int or count < 6 or type(stride) is not int or stride < 3:
        raise ValueError("min_front_frames 至少为 6，held_out_every 至少为 3")
    train = [view for i, view in enumerate(views, 1) if i % stride != 0]
    held_out = [view for i, view in enumerate(views, 1) if i % stride == 0]
    if len(views) < count or len(train) < 4 or not held_out:
        raise ValueError(f"D435i 有效帧不足：共 {len(views)}，训练 {len(train)}，留出 {len(held_out)}；"
                         f"被拒帧：{rejected[:8]}")
    # 所有 D435i 图像来自同一固定板姿态。使用出厂内参，避免在单一平面姿态下同时估计内参。
    camera_board = _fit_static_board(train, k, dist, options["robust_loss_px"])

    def metrics(group):
        return [{
            "image": view.image, "pnp_rmse_px": view.pnp_rmse,
            "shared_board_rmse_px": rmse(_project(camera_board, view.points, k, dist) - view.pixels),
        } for view in group]

    training, validation = metrics(train), metrics(held_out)
    worst = max(v["shared_board_rmse_px"] for v in validation)
    passed = worst <= options["max_held_out_rmse_px"]
    transforms = {}
    if passed:
        camera_board = _fit_static_board(views, k, dist, options["robust_loss_px"])
        # 左乘基座到板、右乘板到主视角，将相机系坐标变换到右臂基座。
        base_camera = base_board @ rigid_inverse(camera_board)
        transforms = {
            "T_base_cam_front": base_camera.tolist(),
            "T_cam_front_board": camera_board.tolist(),
            "T_base_board": base_board.tolist(),
        }
    report = {
        "mode": "front", "method": "fixed_board_via_wrist", "accepted": passed,
        "unit_translation": "m", "transforms": transforms, "camera": camera,
        "wrist_reference": {
            "run": str(wrist_run.resolve()), "camera_serial": wrist_session["camera"].get("serial"),
            "held_out_worst_rmse_px": wrist_result["held_out_worst_rmse_px"],
        },
        "train": training, "held_out": validation, "rejected_frames": rejected,
        "held_out_worst_rmse_px": worst, "held_out_threshold_px": options["max_held_out_rmse_px"],
    }
    if inverse_brown is not None:
        report["reprojection_space"] = "rectified_pixels"
    write_json(run / "result.json", report)
    logging.info("D435i 静态板留出帧最差 RMSE %.3f px，结果 %s", worst, run / "result.json")
    return passed
