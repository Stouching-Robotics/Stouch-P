"""双路夹爪的公开接口。

推荐传入 ``{"left": 端口号, "right": 端口号}``；底层兼容的端口参数也会
原样传递。使用完毕应调用 :meth:`close`。
"""

from ..algorithm.sensor_gripper import Gripper as _Engine


class Gripper:
    """夹爪双传感器同步采集与力读取封装。"""

    def __init__(self, usb_ids, mode=0):
        self._engine = _Engine(usb_ids, mode)

    def calibrate(self, calibration_frames: int = 5):
        """按指定帧数执行夹爪双路校准。"""
        return self._engine.calibrate(calibration_frames)

    def update(self, mode=None):
        """同步更新各传感器；``mode=None`` 时沿用构造/当前模式。"""
        return self._engine.update(mode)

    def get_forces(self) -> dict:
        """返回按键名索引的各路三轴力，例如 ``result["left"]``。"""
        return self._engine.get_forces()

    def close(self) -> None:
        """释放夹爪各传感器持有的相机等资源。"""
        return self._engine.close()
