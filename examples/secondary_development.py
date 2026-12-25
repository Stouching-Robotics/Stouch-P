"""SDK 3.4.1 二次开发示例：读取三轴力并调用后处理 API。

在 SDK 根目录运行：
    python examples/secondary_development.py

默认打开 USB 端口 0，采集 3 帧后释放相机。请先确认没有其他程序占用设备。
"""

from __future__ import annotations

import sys
from pathlib import Path

SDK_ROOT = Path(__file__).resolve().parents[1]
if str(SDK_ROOT) not in sys.path:
    sys.path.insert(0, str(SDK_ROOT))

from api import SensorFunction, TouchSensor
from api import __all__ as PUBLIC_API


def main(usb_id: int = 0, frames: int = 3) -> None:
    """演示公开 API 的标准调用生命周期。"""
    print("SDK 公开接口:", ", ".join(PUBLIC_API))
    sensor = TouchSensor(usb_id=usb_id)
    postprocess = SensorFunction()
    try:
        info = sensor.get_device_info()
        print("设备信息:", info if info is not None else "XU 信息不可用")
        for _ in range(frames):
            sensor.update(mode=0)
            fx, fy, fz = sensor.get_total_data()
            magnitude, angle = postprocess.get_2DForce(fx, fy)
            print(
                f"Fx={fx:.3f}  Fy={fy:.3f}  Fz={fz:.3f}  "
                f"平面合力={magnitude:.3f}  方向={angle:.2f}°"
            )
    finally:
        sensor.release()


if __name__ == "__main__":
    main()
