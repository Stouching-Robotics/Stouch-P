"""单路视触觉传感器的公开接口。

该类是 SDK 的稳定调用入口。业务代码只依赖本文件的公开方法即可完成
设备初始化、逐帧采样、取力和释放；无需访问受保护的内部实现。
"""

from ..algorithm.touch_sensor import TouchSensor as _Engine


class TouchSensor:
    """单路视触觉传感器。

    参数:
        usb_id: 传感器相机端口号，例如 ``0``。

    构造时完成相机初始化、Flash 标定参数读取和基线准备。使用完毕应调用
    :meth:`release` 释放相机。
    """

    def __init__(self, usb_id: int):
        self._engine = _Engine(usb_id)

    def get_device_info(self) -> dict | None:
        """返回当前设备的识别信息；XU 设备信息不可用时返回 ``None``。"""
        if self._engine.xu_camera and self._engine.xu_camera.is_available():
            return self._engine.xu_camera.get_device_info()
        return None

    def update(self, mode: int):
        """采集并处理一帧，供随后读取各力结果。

        ``mode`` 为传感器/显示工作模式；常见单路采集使用 ``0``。
        具体返回值的含义见 API 参考与所用模式的说明。
        """
        return self._engine.update(mode)

    def release(self) -> None:
        """释放相机及内部运行资源。"""
        return self._engine.release()

    def search_ports(self) -> list[int]:
        """返回当前可扫描到的可用相机端口号列表。"""
        return self._engine.search_ports()

    def get_total_data(self):
        """返回最近一帧的浮点三轴合力 ``(Fx, Fy, Fz)``。"""
        return self._engine.get_total_data()

    def get_total_force(self) -> tuple[int, int, int]:
        """返回最近一帧用于显示/输出的整数三轴合力 ``(Fx, Fy, Fz)``，单位 mN。"""
        return self._engine.get_total_force()

    def get_calib_matrix(self) -> tuple[object, object, object]:
        """返回最近一帧的逐像素三轴标定矩阵 ``(fx_matrix, fy_matrix, fz_matrix)``。"""
        return self._engine.fx_matrix, self._engine.fy_matrix, self._engine.fz_matrix
