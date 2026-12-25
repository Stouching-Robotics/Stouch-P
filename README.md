# Stouch 视触觉传感器 SDK 3.4.1

Windows x64 二次开发发行包 · 2026-12

本包提供可直接调用的明文 Python API，以及由 PyArmor 运行时保护的底层实现。你可以在自己的项目中通过 `api` 顶层入口完成实时采集、三轴力读取、后处理和多传感器组合，无需修改受保护核心。

> 本包是 SDK 二次开发包，不包含桌面 GUI 的源码或测试上位机。桌面软件以独立加密 EXE 交付。

## 环境

- Windows x86_64；已在 Python 3.12.4 x64 实机验证。
- `requirements.txt` 列出 Python 依赖。建议在独立虚拟环境安装：

```powershell
cd D:\Work\sightac_sdk
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe examples\secondary_development.py
```

请将压缩包整体解压到较短路径，并保留 `api/`、`pyarmor_runtime_000000/` 和 `api/lib/windows_x86_64/SonixCamera.dll` 的相对位置。示例默认打开 USB 摄像头索引 0，采集 3 帧后释放；运行时请先退出其他占用相机的软件。

## 公开 API

```python
from api import TouchSensor, SensorFunction, Gripper, SensorHand
from api import VERSION

sensor = TouchSensor(usb_id=0)
post = SensorFunction()
try:
    sensor.update(mode=0)
    fx, fy, fz = sensor.get_total_data()   # 浮点三轴力
    total = sensor.get_total_force()       # 整数 mN 输出
    magnitude, angle = post.get_2DForce(fx, fy)
finally:
    sensor.release()
```

- `TouchSensor`：单路相机采集、设备信息、三轴力与逐像素矩阵读取。
- `SensorFunction`：不访问硬件的力方向、合力、摩擦系数和接触状态后处理。
- `Gripper`、`SensorHand`：双路夹爪与五指多传感器的公开组合封装；实际运行需要对应数量的设备。

完整方法签名与参数请参阅 [二次开发接口说明](docs/secondary_development.md) 和 [API 接口参考](docs/api_reference.md)。可直接运行 [最小示例](examples/secondary_development.py)，并在自己的模块中封装或扩展公开类。

## 公开内容与受保护核心

| 路径 | 内容 |
|---|---|
| `api/__init__.py`、`api/interfaces/*.py` | 可阅读和修改的公开入口、签名与接口说明 |
| `examples/`、`docs/`、`requirements.txt` | 示例、接口文档、依赖清单 |
| `api/algorithm/*.py`、`api/hardware/xu_camera.py` | 受保护的算法与硬件访问实现，随包提供并由公开接口调用 |
| `pyarmor_runtime_000000/`、`api/lib/windows_x86_64/` | Windows 运行库，必须保留，无需另外安装或配置 PyArmor |

请以公开 API 作为业务集成契约，不要依赖以下划线开头的内部对象。修改自己的上层代码或明文接口后，如需升级核心，请保留并重新验证自己的派生版本。

## 版本与校验

- SDK：`3.4.1(2026.12)`
- 包内 `SHA256SUMS.txt` 列出发行文件的 SHA-256，可在解压目录用 `Get-FileHash -Algorithm SHA256 <文件>` 核对。
- 本发行包仅提供 Windows x86_64 运行时。PyArmor 为基础混淆保护，不等同于开放核心源码或不可逆加密。
