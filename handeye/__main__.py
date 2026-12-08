import argparse
import logging
import signal
import sys

from .settings import load_yaml


def _stop_collection(signum, _frame):
    raise KeyboardInterrupt(signal.Signals(signum).name)


def _collect_stage(config, mode, *, manual=False, wrist_run=None, capture_only=False):
    from .acquire import collect

    if not capture_only:
        from .solve import solve

        if mode == "front":
            from .board import load_board
            from .solve import load_wrist_reference

            load_wrist_reference(wrist_run, load_board(config["board"]))

    run = collect(config, mode, manual=manual)
    print(run, flush=True)
    if capture_only:
        return run, True
    # 采集函数返回时已释放设备，求解只读取本次保存的数据。
    logging.info("采集完成，开始求解 %s", run)
    accepted = solve(run, config["solver"], wrist_run=wrist_run)
    if accepted:
        logging.info("标定通过验收，结果已保存到 %s", run / "result.json")
    else:
        logging.error("标定未通过验收，详见 %s", run / "result.json")
    return run, accepted


def _collect_joint(config, *, manual):
    from .acquire import new_run_directory
    from .camera import profiles
    from .storage import read_json, write_json

    # 先确认固定视角档位，避免腕部采完才发现配置的 D435i 不可用。
    front_camera = config["cameras"]["front"]
    selected = (front_camera["width"], front_camera["height"], front_camera["fps"])
    if selected not in (available := profiles(front_camera)):
        raise ValueError(f"D435i 指定彩色流 {selected} 不可用：{available}")
    root = new_run_directory(config["capture"]["output_root"], "joint")
    config = {**config, "capture": {**config["capture"], "output_root": str(root)}}
    logging.info("联合标定目录 %s", root)
    wrist_run, accepted = _collect_stage(config, "wrist", manual=manual)
    report = {"mode": "joint", "accepted": False, "unit_translation": "m",
              "wrist_result": str(wrist_run.relative_to(root) / "result.json"), "transforms": {}}
    if accepted:
        try:
            input("保持标定板和 D435i 原位。确认机械臂未遮挡标定板，按 Enter 开始固定视角采集 > ")
        except EOFError:
            raise RuntimeError("固定视角采集等待现场确认，请在交互终端中运行") from None
        front_run, accepted = _collect_stage(config, "front", wrist_run=wrist_run)
        report["front_result"] = str(front_run.relative_to(root) / "result.json")
        if accepted:
            report["accepted"] = True
            report["transforms"] = {
                **read_json(wrist_run / "result.json")["transforms"],
                **read_json(front_run / "result.json")["transforms"],
            }
    write_json(root / "result.json", report)
    logging.info("联合标定结果 %s", root / "result.json")
    return 0 if accepted else 2


def main():
    parser = argparse.ArgumentParser(description="Piper X 右腕 D405 与主视角 D435i 手眼标定")
    parser.add_argument("--config", default="config/calibration.yaml", help="标定配置文件")
    commands = parser.add_subparsers(dest="command", required=True)
    for name, help_text in (
        ("probe", "列出指定相机的原生彩色流档位"),
        ("preview", "采一张原分辨率图并检查标定板识别"),
        ("check", "离线检查已配置点位之间的碰撞"),
        ("collect", "采集完成后自动求解，结果写入本次采集目录"),
    ):
        command = commands.add_parser(name, help=help_text)
        choices = {"check": ("wrist",), "collect": ("wrist", "front", "joint")}
        command.add_argument("mode", choices=choices.get(name, ("wrist", "front")))
        if name == "preview":
            command.add_argument("image", help="保存为 PNG 的路径")
        elif name == "collect":
            command.add_argument("--manual", action="store_true", help="右腕由操作者摆位，回车拍摄")
            command.add_argument("--wrist-run", help="主视角使用的已验收右腕采集目录")
            command.add_argument("--capture-only", action="store_true", help="仅保存采集数据，稍后离线求解")
    recorder = commands.add_parser("record-waypoint", help="读取右臂当前稳定位姿，追加到独立点位 YAML")
    recorder.add_argument("name", help="新点位名称")
    recorder.add_argument("--output", help="指定一个点位 YAML，默认使用配置中的 waypoints 路径")
    recorder.add_argument("--capture", action="store_true", help="自动经过该端点时额外停车拍摄")
    solver = commands.add_parser("solve", help="对某次采集离线求解并验证")
    solver.add_argument("run", help="包含 session.json 的采集目录")
    solver.add_argument("--wrist-run", help="主视角间接标定使用的已验收右腕采集目录")
    args = parser.parse_args()
    if args.command == "collect":
        if args.manual and args.mode == "front":
            parser.error("--manual 用于单独腕部或联合流程的腕部阶段")
        if args.mode == "joint" and args.capture_only:
            parser.error("联合流程需要自动求解，请移除 --capture-only")
        if args.wrist_run is not None and (args.mode != "front" or args.capture_only):
            parser.error("--wrist-run 仅用于需要自动求解的主视角采集")
        if args.mode == "front" and not args.capture_only and args.wrist_run is None:
            parser.error("主视角采集需要 --wrist-run 指向同一板位姿的已验收右腕采集目录")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    try:
        config = load_yaml(args.config)
        if args.command == "probe":
            from .camera import profiles

            for width, height, fps in profiles(config["cameras"][args.mode]):
                print(f"{width}x{height} @ {fps} fps")
        elif args.command == "preview":
            import time
            from pathlib import Path

            import cv2

            from .board import Board, load_board
            from .camera import ColorCamera

            destination = Path(args.image)
            if destination.suffix.lower() != ".png" or destination.exists():
                raise ValueError("请指定一个尚不存在的 PNG 路径")
            settings = config["capture"]
            poll = settings["camera_poll_s"]
            with ColorCamera(config["cameras"][args.mode]) as cam:
                deadline = time.monotonic() + settings["warmup_s"]
                while time.monotonic() < deadline:
                    cam.discard()
                    time.sleep(poll)
                image, _ = cam.next(settings["frame_timeout_s"], lambda: None, poll)
            if not cv2.imwrite(str(destination), image):
                raise OSError(f"保存失败：{destination}")
            board = Board(load_board(config["board"]))
            _, _, count, area = board.detect(image)
            print(f"{destination}：有效标记 {count}，图像覆盖率 {area:.1%}")
        elif args.command == "check":
            import numpy as np

            from .geometry import Scene
            from .settings import check_motion_settings, wrist_route

            check_motion_settings(config)
            route = wrist_route(config)
            with Scene(config["scene"]) as scene:
                start = route[0].joints_deg
                scene.check(start)
                for stop in route[1:]:
                    target = stop.joints_deg
                    if np.max(np.abs(target - start)) > config["arm"]["max_step_deg"]:
                        raise ValueError(f"{stop.name} 与上一处停点的关节差过大")
                    scene.path(start, target)
                    start = target
            for index, stop in enumerate(route, start=1):
                action = "端点额外拍摄" if stop.capture else "路线端点"
                print(f"{index:02d}  {stop.name}  {action}")
            print(f"{len(route)} 个运动目标通过几何检查，实测起点将在采集前检查")
            print(f"自动采集每累计运动 {config['capture']['interval_s']:g} 秒触发一次停车拍摄")
        elif args.command == "collect":
            signal.signal(signal.SIGTERM, _stop_collection)
            signal.signal(signal.SIGHUP, _stop_collection)
            if args.mode == "joint":
                return _collect_joint(config, manual=args.manual)
            _, accepted = _collect_stage(config, args.mode, manual=args.manual, wrist_run=args.wrist_run,
                                         capture_only=args.capture_only)
            return 0 if accepted else 2
        elif args.command == "record-waypoint":
            from .acquire import record_waypoint

            path, joints = record_waypoint(config, args.name, output=args.output, capture=args.capture)
            print(f"已保存 {args.name} 到 {path}，J1–J6（度）{joints}")
        else:
            from .solve import solve

            return 0 if solve(args.run, config["solver"], wrist_run=args.wrist_run) else 2
    except KeyboardInterrupt:
        logging.error("用户中止")
        return 130
    except (ImportError, OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
        logging.error("%s", exc)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
