"""多指灵巧手的公开接口。

推荐按键名传入各手指端口映射，例如
``{"thumb": 0, "index": 1, "middle": 2, "ring": 3, "little": 4}``；
其他底层兼容的端口参数也会原样传递。使用完毕应调用 :meth:`close`。
"""

from ..algorithm.sensor_hand import SensorHand as _Engine


class SensorHand:
    """五指视触觉传感器同步采集与力读取封装。"""

    def __init__(self, usb_ids, mode=0):
        self._engine = _Engine(usb_ids, mode)

    def calibrate(self, calibration_frames: int = 5):
        """按指定帧数执行多路校准。"""
        return self._engine.calibrate(calibration_frames)

    def update(self, mode=None):
        """同步更新各手指传感器；``mode=None`` 时沿用构造/当前模式。"""
        return self._engine.update(mode)

    def get_forces(self) -> dict:
        """返回按手指键名索引的三轴力，例如 ``result["thumb"]``。"""
        return self._engine.get_forces()

    def close(self) -> None:
        """释放所有手指传感器持有的相机等资源。"""
        return self._engine.close()
