# Stouch SDK 二次开发接口说明

> SDK 3.4.1（Windows x64）｜2026-12-24

## 1. 接入方式：公开接口明文，核心实现受保护

本发行包是可供二次开发的混合包，不是只供最终用户运行的封闭 EXE。推荐通过
`api` 顶层入口调用，无需解密、修改或依赖底层受保护模块。

| 层级 | 文件 | 是否可直接阅读/编辑 | 用途 |
|---|---|---|---|
| 公共入口 | `api/__init__.py` | 明文 | 统一导入与版本号 `VERSION` |
| 公共接口 | `api/interfaces/*.py` | 明文 | 函数签名、说明、调用转接到内部实现 |
| 开发示例 | `examples/secondary_development.py` | 明文 | 顶层公开 API 的单路采集与后处理示例 |
| 平台工具 | `api/platform_utils.py` | 明文 | `OS`、`ARCH`、`TAG` 平台标识 |
| 文档与依赖 | `README.md`、`docs/`、`requirements.txt` | 明文 | 接口参考、环境与部署说明 |
| 核心实现 | `api/algorithm/*.py`、`api/hardware/xu_camera.py` | PyArmor 运行时保护的封装模块 | 供公开接口调用；请勿依赖下划线开头的内部对象 |
| 运行库 | `pyarmor_runtime_000000/`、`api/lib/windows_x86_64/SonixCamera.dll` | 二进制运行库 | 随包提供，必须保留，无需另装 PyArmor |

`api/interfaces` 中的调用入口本身不保密。你可以修改、封装或扩展自己的业务代码，
但不应依赖受保护模块的私有属性或私有方法；公开契约是顶层 `api` 导出的类和
`api/interfaces` 中列出的方法。

## 2. 环境与运行

- 本压缩包为 **Windows x86_64** 发行包，已验证环境为 Python 3.12.4 x64。
- 将压缩包完整解压到较短路径，例如 `D:\Work\sightac_sdk`，保留 `api/` 与
  `pyarmor_runtime_000000/` 的相对位置及 `api/lib/windows_x86_64/SonixCamera.dll`。
- 使用自己的虚拟环境安装依赖，不要复制外部同名 `api` 包覆盖交付目录。

```powershell
cd D:\Work\sightac_sdk
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe examples\secondary_development.py
```

示例默认打开 USB 端口 0，采集 3 帧后释放相机。运行时仅允许一个进程占用同一
摄像头；若 `VideoCapture` 无法打开设备，请先关闭其他采集/测试程序并检查 USB 连接。

## 3. 公开 API 一览

```python
from api import TouchSensor, SensorFunction, Gripper, SensorHand
```

也可从 `api.interfaces` 分别导入以上四类；SDK 版本为 `api.VERSION`。

### TouchSensor：单路实时采集

```python
from api import TouchSensor

sensor = TouchSensor(usb_id=0)
try:
    sensor.update(mode=0)
    raw_fx, raw_fy, raw_fz = sensor.get_total_data()         # 浮点三轴合力
    shown_fx, shown_fy, shown_fz = sensor.get_total_force()  # 整数 mN 输出
    fx_matrix, fy_matrix, fz_matrix = sensor.get_calib_matrix()
finally:
    sensor.release()
```

其他方法：`get_device_info()` 读取可用时的设备信息，`search_ports()` 返回可用端口。
每帧按 `update(...) → get_total_data()/get_total_force()/get_calib_matrix()` 的顺序读取。

### SensorFunction：不访问硬件的后处理

```python
from api import SensorFunction

post = SensorFunction()
magnitude, angle_deg = post.get_2DForce(fx, fy)
force_mag, azimuth_deg, pitch_deg = post.get_3DForce(fx, fy, fz)
cof = post.get_COF(fx, fy, fz)
```

`detect_touch_status(...)` 用于接触状态估计，参数和返回值详见
[API 接口参考](api_reference.md)。后处理类不占用相机，可独立组合到自己的算法或界面。

### Gripper / SensorHand：多路组合封装

- `Gripper({"left": 0, "right": 1}, mode=0)`：`calibrate()`、`update()`、`get_forces()`、`close()`。
- `SensorHand({"thumb": 0, "index": 1, "middle": 2, "ring": 3, "little": 4}, mode=0)`：
  同样的校准、更新、取力与关闭接口。多路采集需要对应数量的真实可用设备。

详细参数和示例结果参见 [API 接口参考](api_reference.md)。

## 4. 二次开发建议

1. 在自己的模块中 `from api import TouchSensor, SensorFunction`，通过组合或继承公开类扩展业务逻辑。
2. 将采样、显示、网络发送/机器人控制分层；后处理不会替你占用设备，可在同一帧结果上重复计算。
3. 相机创建可能耗时，避免在每帧重复构造 `TouchSensor`；退出、异常路径用 `try/finally` 调用 `release()`。
4. 可修改明文接口来适配自己的上层框架；若升级核心包，请合并接口文件改动并重新验证。不要将
   `_engine`、`_touch_part*` 或运行库内部名称作为长期业务契约。
5. 重新分发给第三方时保留本说明、`api/interfaces`、运行库和依赖清单。此包的核心层仍受保护，
   不等同于开放核心算法源码；对外介绍请表述为“开放二次开发 API 的加密内核 SDK”。
