import time

import numpy as np


def _device(rs, config):
    devices = list(rs.context().query_devices())
    detected = []
    for device in devices:
        serial = device.get_info(rs.camera_info.serial_number)
        name = device.get_info(rs.camera_info.name)
        if serial == str(config["serial"]) and config["model"].casefold() in name.casefold():
            return device
        detected.append(f"{name} ({serial})")
    raise RuntimeError(f"缺少指定相机 {config['model']} {config['serial']}，已发现：{detected}")


def profiles(config):
    import pyrealsense2 as rs

    device = _device(rs, config)
    return sorted({
        (v.width(), v.height(), p.fps())
        for sensor in device.query_sensors() for p in sensor.get_stream_profiles()
        if p.stream_type() == rs.stream.color and p.format() == rs.format.bgr8
        for v in [p.as_video_stream_profile()]
    }, reverse=True)


class ColorCamera:
    def __init__(self, config):
        import pyrealsense2 as rs

        self.rs = rs
        self.cfg = config
        self.pipeline = rs.pipeline()
        self.last_number = -1

    def __enter__(self):
        rs, cfg = self.rs, self.cfg
        selected = (cfg["width"], cfg["height"], cfg["fps"])
        available = profiles(cfg)
        if selected not in available:
            raise RuntimeError(f"指定彩色流 {selected} 不可用：{available}")
        request = rs.config()
        request.enable_device(str(cfg["serial"]))
        request.enable_stream(rs.stream.color, *selected[:2], rs.format.bgr8, selected[2])
        active = self.pipeline.start(request)
        try:
            profile = active.get_stream(rs.stream.color).as_video_stream_profile()
            actual = active.get_device().get_info(rs.camera_info.serial_number)
            if actual != str(cfg["serial"]) or (profile.width(), profile.height(), profile.fps()) != selected:
                raise RuntimeError("实际启动的序列号或分辨率与配置不符")
            intr = profile.get_intrinsics()
            model = str(intr.model).rsplit(".", 1)[-1]
            if model not in ("none", "brown_conrady", "modified_brown_conrady", "inverse_brown_conrady"):
                raise ValueError(f"尚未支持 RealSense 畸变模型 {model}")
            coeffs = list(intr.coeffs)
            if model == "none":
                coeffs = [0.0] * 5
            if model == "modified_brown_conrady" and any(coeffs):
                raise ValueError(f"OpenCV 的投影模型与 {model} 不等价，需要此模式下的 Brown–Conrady 内参")
            self.intrinsics = {
                **cfg, "matrix": [[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]],
                "distortion": coeffs, "realsense_model": model,
            }
        except BaseException:
            self.pipeline.stop()
            raise
        return self

    def __exit__(self, *_):
        self.pipeline.stop()

    def discard(self):
        # 清空 SDK 队列并保留帧号屏障，以排除停车之前的旧帧。
        frame = self.pipeline.poll_for_frames()
        if frame:
            color = frame.get_color_frame()
            if color:
                self.last_number = max(self.last_number, color.get_frame_number())

    def next(self, timeout, guard, poll_s):
        self.discard()
        # 再跳过第一帧，给传感器曝光和 USB 队列留出一帧余量。
        skipped = False
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            guard()
            frames = self.pipeline.poll_for_frames()
            color = frames.get_color_frame() if frames else None
            if color and color.get_frame_number() > self.last_number:
                self.last_number = color.get_frame_number()
                if skipped:
                    metadata = {
                        "frame_number": self.last_number,
                        "camera_timestamp_ms": color.get_timestamp(),
                        "timestamp_domain": str(color.get_frame_timestamp_domain()),
                    }
                    return np.asanyarray(color.get_data()).copy(), metadata
                skipped = True
            time.sleep(poll_s)
        raise TimeoutError("等待新的 RealSense 彩色帧超时")
