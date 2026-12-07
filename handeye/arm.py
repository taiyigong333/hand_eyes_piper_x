import logging
import time

import numpy as np
from scipy.spatial.transform import Rotation


def pose_matrix(pose):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler("xyz", pose[3:]).as_matrix()
    result[:3, 3] = pose[:3]
    return result


class RightArm:
    def __init__(self, cfg):
        from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config

        self.cfg = cfg
        if cfg["isolated_right_follower_confirmed"] is not True:
            raise RuntimeError("请确认 CAN 上仅接右从臂，且示教主臂和其他控制程序均已退出")
        config = create_agx_arm_config(
            robot=ArmModel.PIPER_X, firmeware_version=cfg["firmware_profile"],
            channel=cfg["channel"], interface="socketcan", bitrate=cfg["bitrate"],
        )
        self.robot = AgxArmFactory.create_arm(config)
        self.command_sent = False
        self.limits = np.asarray(cfg["limits_deg"])
        self.stamps = {}

    def __enter__(self):
        self.robot.connect()
        try:
            # 首次连接等待反馈；进入运动流程后，反馈异常必须立即终止。
            self._readiness()
            firmware = self.robot.get_firmware(timeout=2.0)
            if not firmware or firmware["software_version"] != self.cfg["expected_firmware"]:
                raise RuntimeError(f"未确认预期右臂固件：{firmware}")
            protection = self.robot.get_crash_protection_rating(timeout=2.0)
            if protection is None or len(protection.msg) != 6 or not all(1 <= value <= 8 for value in protection.msg):
                raise RuntimeError("六轴固件碰撞保护须已启用并可读回；请通过厂商工具检查")
            logging.info("固件碰撞保护等级 %s", protection.msg)
            self.robot.set_speed_percent(self.cfg["speed_percent"])
            self._readiness()
        except BaseException:
            self.robot.disconnect()
            raise
        return self

    def __exit__(self, exc_type, *_):
        try:
            if exc_type and self.command_sent:
                try:
                    self.robot.electronic_emergency_stop()
                except Exception:
                    logging.exception("电子急停指令发送失败，请使用现场物理急停")
        finally:
            self.robot.disconnect()

    def _readiness(self):
        deadline = time.monotonic() + self.cfg["feedback_timeout_s"] * 4
        while True:
            try:
                self.feedback()
                if len(self.stamps) == 9 and all(s[2] for s in self.stamps.values()):
                    return
            except TimeoutError:
                if time.monotonic() >= deadline:
                    raise
            if time.monotonic() >= deadline:
                raise TimeoutError("机械臂反馈没有持续更新")
            time.sleep(self.cfg["poll_s"])

    def _fresh(self, name, packet, now):
        if packet is None or not np.isfinite(packet.timestamp) or packet.timestamp <= 0:
            raise TimeoutError(f"缺少 {name} 反馈")
        # SocketCAN 时间戳来自系统时钟，用它识别阻塞期间积压的旧反馈。
        age = time.time() - packet.timestamp
        if not -self.cfg["feedback_timeout_s"] <= age <= self.cfg["feedback_timeout_s"]:
            raise TimeoutError(f"{name} 反馈时间戳超出允许范围")
        stamp, changed, updated = self.stamps.get(name, (packet.timestamp, now, False))
        if stamp != packet.timestamp:
            stamp, changed, updated = packet.timestamp, now, True
        self.stamps[name] = stamp, changed, updated
        if now - changed > self.cfg["feedback_timeout_s"]:
            raise TimeoutError(f"{name} 反馈已过期")
        return packet.msg

    def feedback(self):
        now = time.monotonic()
        status = self._fresh("status", self.robot.get_arm_status(), now)
        if int(status.arm_status) != 0 or int(status.err_code) != 0:
            raise RuntimeError(f"机械臂碰撞或故障：arm_status={status.arm_status} err_code={status.err_code}")
        if int(status.ctrl_mode) not in (0, 1):
            raise RuntimeError(f"机械臂处于非独立控制模式 {status.ctrl_mode}")
        for joint in range(1, 7):
            driver = self._fresh(f"driver{joint}", self.robot.get_driver_states(joint), now).foc_status
            if driver.collision_status or driver.stall_status or driver.driver_error_status:
                raise RuntimeError(f"关节 {joint} 报告碰撞、堵转或驱动故障")
            if (not driver.driver_enable_status or driver.voltage_too_low or driver.motor_overheating
                    or driver.driver_overcurrent or driver.driver_overheating):
                raise RuntimeError(f"关节 {joint} 未使能或驱动状态异常")
        q = np.rad2deg(np.asarray(self._fresh("joints", self.robot.get_joint_angles(), now), dtype=float))
        pose = np.array(self._fresh("flange", self.robot.get_flange_pose(), now), dtype=float)
        if q.shape != (6,) or pose.shape != (6,) or not np.isfinite(q).all() or not np.isfinite(pose).all():
            raise RuntimeError("机械臂反馈包含无效关节或法兰位姿")
        eps = self.cfg["arrival_deg"]
        if np.any(q < self.limits[:, 0] - eps) or np.any(q > self.limits[:, 1] + eps):
            raise RuntimeError("实测关节越界")
        return q, pose, int(status.motion_status) == 0

    def preflight(self, scene, points):
        q, pose, stopped = self.feedback()
        if not stopped:
            raise RuntimeError("预检起点必须处于停止状态")
        scene.verify_pose(q, pose)
        for name, target in points:
            self.check_leg(scene, q, target, name)
            q = target
        self.feedback()

    def check_leg(self, scene, start, target, name):
        if np.max(np.abs(target - start)) > self.cfg["max_step_deg"]:
            raise ValueError(f"{name} 与前一点的关节差过大，请补充中间点")
        try:
            scene.path(start, target)
        except RuntimeError as exc:
            raise RuntimeError(f"到达 {name} 的路径未通过碰撞检查：{exc}") from exc

    def still(self, reference, sample, target):
        q, pose, reached = sample
        q0, pose0, reached0 = reference
        drift = Rotation.from_euler("xyz", [pose0[3:], pose[3:]])
        angle = np.rad2deg((drift[0].inv() * drift[1]).magnitude())
        return (reached0 and reached and np.max(np.abs(q0 - target)) <= self.cfg["arrival_deg"]
                and np.max(np.abs(q - target)) <= self.cfg["arrival_deg"]
                and np.max(np.abs(q - q0)) <= self.cfg["stationary_deg"]
                and np.linalg.norm(pose[:3] - pose0[:3]) * 1000 <= self.cfg["flange_drift_mm"]
                and angle <= self.cfg["flange_drift_deg"])

    def move_and_settle(self, scene, name, target, settle_s):
        start, pose, stopped = self.feedback()
        if not stopped:
            raise RuntimeError("上一动作尚未停止")
        scene.verify_pose(start, pose)
        self.check_leg(scene, start, target, name)
        checked = self.feedback()
        if not self.still((start, pose, stopped), checked, start):
            raise RuntimeError("预检期间起始位姿发生变化")
        self.command_sent = True
        self.robot.move_j(np.deg2rad(target).tolist())
        reference = None
        since = None
        deadline = time.monotonic() + self.cfg["motion_timeout_s"]
        while time.monotonic() < deadline:
            sample = self.feedback()
            scene.check(sample[0])
            if reference is None or not self.still(reference, sample, target):
                reference = sample
                since = time.monotonic()
            elif time.monotonic() - since >= settle_s:
                return sample
            time.sleep(self.cfg["poll_s"])
        raise TimeoutError(f"{name} 到位或稳定等待超时")
