"""
Stouch 视触觉传感器 SDK 的公开 API 入口。

二次开发请从本模块导入公开类，例如::

    from api import TouchSensor, SensorFunction

本文件及 ``api.interfaces`` 下的接口定义均为可直接阅读的明文；
底层采集、标定与算法实现由随包受保护模块提供。
"""

VERSION = "3.4.1(2026.12)"

from .interfaces.touch import TouchSensor
from .interfaces.function import SensorFunction
from .interfaces.gripper import Gripper
from .interfaces.hand import SensorHand

__all__ = ["TouchSensor", "SensorFunction", "Gripper", "SensorHand"]
