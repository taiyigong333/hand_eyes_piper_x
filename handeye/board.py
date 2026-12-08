import json
from pathlib import Path

import cv2
import numpy as np


def load_board(config):
    path = Path(config["id_map"])
    if path == Path("config/board_id_map.json") and not path.exists():
        path = Path("config/boards/aruco_id_map.json")
    with path.open(encoding="utf-8") as stream:
        mapping = json.load(stream)
    return {**config, "mapping": mapping}


class Board:
    def __init__(self, config):
        pitch, side = config["cell_length_m"], config["marker_length_m"]
        if not np.isfinite([pitch, side]).all() or not 0 < side <= pitch:
            raise ValueError("标定板标记边长必须为正且不大于格子间距")
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, config["dictionary"]))
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(dictionary, params)
        self.model = {}
        occupied = set()
        for name, (row, col, rotation) in config["mapping"].items():
            marker = int(name)
            if (not 0 <= marker < len(dictionary.bytesList) or not 0 <= row < config["rows"]
                    or not 0 <= col < config["columns"] or rotation not in (0, 1, 2, 3)
                    or marker in self.model or (row, col) in occupied):
                raise ValueError(f"标定板 ID {name} 的位置、旋转或编号无效")
            occupied.add((row, col))
            x, y = (pitch - side) / 2 + pitch * np.asarray([col, row])
            corners = np.array([[x, y, 0], [x + side, y, 0],
                                [x + side, y + side, 0], [x, y + side, 0]])
            # 兼容旧板的 [row, col, rot] 定义，rot 指定检测角点和物理角点的对应关系。
            self.model[marker] = np.roll(corners, -rotation, axis=0)
        if not self.model:
            raise ValueError("标定板 ID 映射为空")

    def detect(self, image):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            raise ValueError("图像中未检测到标记")
        ids = ids.ravel()
        visible = [(int(marker), pts.reshape(4, 2)) for marker, pts in zip(ids, corners)
                   if marker in self.model]
        if not visible:
            raise ValueError("图像中未检测到标定板上的有效 ID")
        if len({marker for marker, _ in visible}) != len(visible):
            raise ValueError("图像中同一标定板 ID 出现多次")
        model = np.vstack([self.model[marker] for marker, _ in visible])
        pixels = np.vstack([pts for _, pts in visible])
        area = cv2.contourArea(cv2.convexHull(pixels.astype(np.float32))) / gray.size
        return model, pixels, len(visible), area
