import math
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def _box(spec):
    center, size = [np.asarray(spec[key], dtype=float) for key in ("center_m", "size_m")]
    if (center.shape != (3,) or size.shape != (3,) or not np.isfinite(center).all()
            or not np.isfinite(size).all() or np.any(size <= 0)):
        raise ValueError("碰撞盒需要三个有限坐标和三个正尺寸")
    return center, size / 2


class Scene:
    def __init__(self, config, *, reviewed=True):
        if reviewed and config["reviewed"] is not True:
            raise ValueError("请先现场量测并确认 scene.reviewed")
        self.cfg = config
        self.obstacles = [(*_box(spec), spec.get("supports_base") is True) for spec in config["obstacles"]]
        self.tools = [_box(spec) for spec in config["tool_boxes"]]
        if reviewed and (not self.obstacles or not self.tools):
            raise ValueError("须配置工具包络及工位障碍物")

    def __enter__(self):
        import pybullet as bullet

        self.p = bullet
        self.client = bullet.connect(bullet.DIRECT)
        try:
            self._load()
        except BaseException:
            bullet.disconnect(physicsClientId=self.client)
            raise
        return self

    def _load(self):
        p, cid = self.p, self.client
        model = Path(self.cfg["urdf"]).resolve()
        root = ET.parse(model)
        # 使用官方碰撞网格。展开 ROS 包路径后，只让 Bullet 加载碰撞所需的几何。
        for link in root.findall("link"):
            for visual in link.findall("visual"):
                link.remove(visual)
            if link.find("inertial") is None:
                inertial = ET.SubElement(link, "inertial")
                ET.SubElement(inertial, "mass", value="0")
                ET.SubElement(inertial, "inertia", **dict.fromkeys(
                    ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"), "0"))
        for mesh in root.iter("mesh"):
            filename = mesh.attrib["filename"]
            if filename.startswith("package://"):
                package, relative = filename[10:].split("/", 1)
                anchor = next((parent for parent in model.parents if parent.name == package), None)
                if anchor is None:
                    raise ValueError(f"无法解析碰撞模型路径 {filename}")
                filename = anchor / relative
            else:
                filename = model.parent / filename
            mesh.set("filename", str(Path(filename).resolve(strict=True)))
        with tempfile.TemporaryDirectory() as temp:
            expanded = Path(temp) / "model.urdf"
            root.write(expanded, encoding="utf-8")
            self.body = p.loadURDF(str(expanded), useFixedBase=True, physicsClientId=cid)
        joints = [p.getJointInfo(self.body, idx, physicsClientId=cid)
                  for idx in range(p.getNumJoints(self.body, physicsClientId=cid))]
        self.joints = [next(j[0] for j in joints if j[1].decode() == f"joint{i}") for i in range(1, 7)]
        flange_joints = [j[0] for j in joints if j[1].decode() == self.cfg["flange_joint"]]
        if len(flange_joints) != 1:
            raise ValueError("碰撞模型未找到唯一配置的法兰关节")
        self.flange = flange_joints[0]
        # 官方固定夹爪模型作为底线，现场另配工具盒覆盖活动夹指和相机。
        self.links = {idx: name for idx, name in
                      [(-1, p.getBodyInfo(self.body, physicsClientId=cid)[0].decode())]
                      + [(j[0], j[12].decode()) for j in joints]
                      if p.getCollisionShapeData(self.body, idx, physicsClientId=cid)}
        # 相邻结构有装配接触。将法兰和夹爪刚体归入末端组件，远端连杆仍参与检查。
        stages = {-1: 0}
        for j in joints:
            stages[j[0]] = stages[j[16]] + int(j[0] in self.joints)
        self.self_pairs = [(a, b) for a in self.links for b in self.links
                           if a < b and abs(stages[a] - stages[b]) >= 2]
        self.tool_pairs = [a for a in self.links if stages[a] <= len(self.joints) - 2]
        self.static_ids = [(self._body_box(center, half), supports_base)
                           for center, half, supports_base in self.obstacles]
        self.tool_ids = [self._body_box(center, half) for center, half in self.tools]

    def _body_box(self, center, half):
        p, cid = self.p, self.client
        shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=half, physicsClientId=cid)
        return p.createMultiBody(baseCollisionShapeIndex=shape, basePosition=center, physicsClientId=cid)

    def __exit__(self, *_):
        self.p.disconnect(physicsClientId=self.client)

    def _set(self, degrees):
        p, cid = self.p, self.client
        for joint, value in zip(self.joints, np.deg2rad(degrees)):
            p.resetJointState(self.body, joint, value, physicsClientId=cid)
        flange = p.getLinkState(self.body, self.flange, computeForwardKinematics=True, physicsClientId=cid)
        pos, orientation = flange[4:6]
        rotation = Rotation.from_quat(orientation)
        for (center, _), body in zip(self.tools, self.tool_ids):
            p.resetBasePositionAndOrientation(body, pos + rotation.apply(center), orientation, physicsClientId=cid)
        return np.asarray(pos), rotation

    def verify_pose(self, degrees, pose):
        pos, rotation = self._set(degrees)
        angle = (rotation.inv() * Rotation.from_euler("xyz", pose[3:])).magnitude()
        distance_mm = np.linalg.norm(pos - pose[:3]) * 1000
        if distance_mm > self.cfg["model_pose_tolerance_mm"] or np.rad2deg(angle) > self.cfg["model_pose_tolerance_deg"]:
            raise RuntimeError(f"模型与实测法兰不一致：{distance_mm:.1f} mm，{np.rad2deg(angle):.1f}°")

    def check(self, degrees):
        self._set(degrees)
        p, margin, cid = self.p, self.cfg["margin_m"], self.client
        for a, b in self.self_pairs:
            if p.getClosestPoints(self.body, self.body, self.cfg["self_margin_m"], a, b, physicsClientId=cid):
                raise RuntimeError(f"连杆间距不足：{self.links[a]} / {self.links[b]}")
        for idx, (obstacle, supports_base) in enumerate(self.static_ids, start=1):
            contacts = p.getClosestPoints(self.body, obstacle, margin, physicsClientId=cid)
            if (any(not supports_base or self.links.get(contact[3]) != "base_link" for contact in contacts)
                    or any(p.getClosestPoints(t, obstacle, margin, physicsClientId=cid) for t in self.tool_ids)):
                raise RuntimeError(f"机械臂或工具与工位障碍盒 {idx} 间距不足")
        for tool in self.tool_ids:
            for idx in self.tool_pairs:
                if p.getClosestPoints(self.body, tool, margin, idx, -1, physicsClientId=cid):
                    raise RuntimeError(f"工具与连杆 {self.links[idx]} 间距不足")

    def path(self, start, end):
        count = max(1, math.ceil(np.max(np.abs(end - start)) / self.cfg["sample_step_deg"]))
        for alpha in np.linspace(0.0, 1.0, count + 1):
            self.check(start + alpha * (end - start))
