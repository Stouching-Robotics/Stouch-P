"""视触觉传感器后处理公开接口（纯计算，不访问硬件）。"""

from ..algorithm.sensor_function import SensorFunction as _Engine


class SensorFunction:
    """力方向、合力、摩擦系数和接触状态的后处理工具。"""

    def __init__(self, touch_thresholds=None):
        """创建后处理对象；``touch_thresholds`` 可传入自定义接触阈值。"""
        self._engine = _Engine(touch_thresholds)

    def get_2DForce(self, fx_total, fy_total) -> tuple[float, float]:
        """返回平面合力及其方向角，二元组为 ``(magnitude, angle_deg)``。"""
        return self._engine.get_2DForce(fx_total, fy_total)

    def get_3DForce(self, fx_total, fy_total, fz_total) -> tuple[float, float, float]:
        """返回空间力描述，三元组为 ``(magnitude, azimuth_deg, pitch_deg)``。"""
        return self._engine.get_3DForce(fx_total, fy_total, fz_total)

    def get_COF(self, fx_total, fy_total, fz_total) -> float:
        """根据三轴力计算摩擦系数估计值。"""
        return self._engine.get_COF(fx_total, fy_total, fz_total)

    def detect_touch_status(self, *args, **kwargs):
        """检测接触状态并返回 ``(status, history)``。

        参数包含法向力、Hue 矩阵及可选阈值/历史等，完整签名与用法见
        ``docs/api_reference.md``。
        """
        return self._engine.detect_touch_status(*args, **kwargs)
